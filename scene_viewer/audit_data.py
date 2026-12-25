"""Read-only cross-check of the local Mini catalog and rendered frame inputs."""
import math
from bisect import bisect_left
from collections import Counter
from contextlib import closing
import numpy as np
from library import INDEX, MINI, ro


def check_index():
    counts = Counter()
    with closing(ro(INDEX)) as idx:
        logs = idx.execute("select * from logs order by id").fetchall()
        assert {r["log"] for r in logs} == {p.stem for p in MINI.glob("*.db")}
        for log in logs:
            with closing(ro(MINI / (log["log"] + ".db"))) as db:
                city = db.execute("select map_version from log").fetchone()[0]
                assert city.replace(".gpkg", "") == log["city"]
                assert [r[0] for r in db.execute("select channel from lidar")] == ["MergedPointCloud"]
                tags = {}
                for token, tag in db.execute("select lidar_pc_token,type from scenario_tag"):
                    tags.setdefault(token.hex(), set()).add(tag)
                rows = db.execute("""select p.token,p.timestamp,e.vx,e.vy from lidar_pc p
                    left join ego_pose e on p.ego_pose_token=e.token order by p.timestamp""").fetchall()
                times = [r[1] for r in rows]
                assert (times[0], times[-1]) == (log["start"], log["end"])
                assert len(set(times)) == len(times)
                indexed = idx.execute("select * from frame where lid=? order by ts", (log["id"],)).fetchall()
                assert len(rows) == len(indexed)
                for i, ((token, ts, vx, vy), r) in enumerate(zip(rows, indexed)):
                    key = token.hex()
                    assert (key, ts, round(math.hypot(vx, vy)*100)) == (r["token"], r["ts"], r["speed"])
                    expected = tags.pop(key, set())
                    assert sorted(expected) == (r["tags"].split(",") if r["tags"] else [])
                    reps = r["reps"].split(",") if r["reps"] else []
                    assert set(reps) <= expected
                    counts["tags"] += len(expected)
                    counts["reps"] += len(reps)
                    if reps:
                        start = max(times[0], min(ts-3000000, times[-1]+50000-15000000))
                        if (i-bisect_left(times, start)) % 2:
                            counts["legacy_skipped_reps"] += len(reps)
                assert not tags
                counts["frames"] += len(rows)
                counts["logs"] += 1
        assert counts["frames"] == idx.execute("select count(*) from frame").fetchone()[0]
    print(dict(counts), flush=True)


def check_clip(token):
    from render import Film, L, MW, H, LIGHTS

    film = Film(token)
    row = film.row
    stats = Counter()
    stats["clips"] = 1
    stats["missing_anchor"] = int(token not in film.scene._lidarpc_tokens)
    assert film.tokens[film.tag_index] == token
    assert film.timestamps[film.tag_index] == row["ts"]
    categories = "vehicle pedestrian bicycle traffic_cone barrier czone_sign generic_object".split()
    with closing(ro(MINI / (row["log"] + ".db"))) as db:
        keys = [r[0].hex() for r in db.execute(
            "select token from lidar_pc where timestamp between ? and ? order by timestamp",
            (int(film.timestamps[0]), int(film.timestamps[-1])))]
        assert keys == list(film.tokens)
        t0 = None
        for i, key in enumerate(film.scene._lidarpc_tokens):
            raw = bytes.fromhex(key)
            ts, x, y, w, a, b, c, vx, vy = db.execute(
                """select p.timestamp,e.x,e.y,e.qw,e.qx,e.qy,e.qz,e.vx,e.vy
                   from lidar_pc p join ego_pose e on e.token=p.ego_pose_token where p.token=?""",
                (raw,),
            ).fetchone()
            t0 = t0 or ts
            assert ts == film.timestamps[i]
            assert round(film.times[i]*1e6) == ts-t0
            assert abs(film.speeds[i]-3.6*math.hypot(vx, vy)) < 1e-8
            yaw = math.atan2(2*(w*c-a*b), w*w+a*a-b*b-c*c)
            offset = (4.049-1.127)/2
            expected = (x+offset*math.cos(yaw), y+offset*math.sin(yaw), yaw, 5.176, 2.297)
            np.testing.assert_allclose(film.poses[i], expected, rtol=0, atol=1e-7)
            actors, lights = film.data[i]
            boxes = Counter((categories.index(r[0]), tuple(r[1:])) for r in db.execute(
                """select c.name,b.x,b.y,b.yaw,b.length,b.width from lidar_box b
                   left join track t on b.track_token=t.token left join category c on t.category_token=c.token
                   where b.lidar_pc_token=?""", (raw,)))
            assert Counter(actors) == boxes, (key, boxes-Counter(actors))
            signals = [(str(k), v.upper()) for k, v in db.execute(
                "select lane_connector_id,status from traffic_light_status where lidar_pc_token=?", (raw,))]
            assert Counter(signals) == Counter(lights.items()), key
            stats["frames"] += 1
            stats["objects"] += len(actors)
            stats["signals"] += len(signals)
            if i in (0, film.n//2, film.n-1) or key == token:
                assert film.frame(i).size == (1920, 1080)
                stats["rendered"] += 1
            zero = film.path[i] - [MW//2, H//2]
            expected_keys = {k for k, v in signals if k in film.signals and v in LIGHTS
                             and all(0 <= x < limit for x, limit in zip(film.signals[k]-zero, (MW, H)))}
            markers = list(film.signal_markers(lights, zero))
            assert {m[0] for m in markers} == expected_keys
            assert len({m[1] for m in markers}) == len(expected_keys)
            stats["markers"] += len(markers)
            groups = {}
            for k, v in signals:
                if k in film.signals and v in LIGHTS:
                    px, py = film.signals[k]-film.path[i]
                    if k in expected_keys:
                        groups.setdefault((px,py),set()).add(v)
                        stats["visible_signals"] += 1
            stats["conflicting_pixels"] += sum(len(v)>1 for v in groups.values())
    for k, point in film.signals.items():
        line = film.map_api.get_map_object(k, L.LANE_CONNECTOR).baseline_path.linestring
        assert np.array_equal(film.project(line.coords[0]), point)
        stats["connectors"] += 1
    print(token, row["city"], dict(stats), flush=True)
    return stats


if __name__ == "__main__":
    check_index()
    with closing(ro(INDEX)) as idx:
        tokens = [r[0] for r in idx.execute("""select token from frame join logs on lid=id
                   where reps like '%stopping_at_traffic_light%' group by city""")]
    print(sum((check_clip(k) for k in ["f2ad1e638a4c5586", "482f5034d32559f3", *tokens]), Counter()))
