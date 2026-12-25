"""Index every lidar anchor once. Retain every scenario_tag, including overlaps."""

import json
import os
import math
import sqlite3
from contextlib import closing
from library import HERE, RESEARCH, MINI, RESULTS, INDEX, LABELS, CITIES, ro


def build():
    RESULTS.mkdir(exist_ok=True, parents=True)
    temp = INDEX.with_suffix(".%s.tmp" % os.getpid())
    files = sorted(MINI.glob("*.db"))
    if not files:
        raise FileNotFoundError(MINI)
    split = RESEARCH / "DSMPlanner/split.json"
    tests = (
        {r["token"]: r["type"] for r in json.loads(split.read_text())["test"]}
        if split.exists()
        else {}
    )
    with closing(sqlite3.connect(temp)) as c:
        c.executescript(
            """
        create table logs(id integer primary key,log text,city text,start integer,end integer);
        create table frame(token text primary key,lid integer,ts integer,speed integer,tags text,reps text,test text);
        """
        )
        for i, file in enumerate(files):
            with closing(ro(file)) as db:
                city = db.execute("select map_version from log").fetchone()[0].replace(".gpkg", "")
                start, end = db.execute(
                    "select min(timestamp),max(timestamp) from lidar_pc"
                ).fetchone()
                c.execute("insert into logs values(?,?,?,?,?)", (i, file.stem, city, start, end))
                tags = {}
                for token, t in db.execute(
                    "select distinct lidar_pc_token,type from scenario_tag order by type"
                ):
                    if t not in LABELS:
                        raise ValueError(t)
                    tags.setdefault(token, []).append(t)
                records = []
                previous = {}
                groups = []
                for token, ts, vx, vy in db.execute(
                    """select l.token,l.timestamp,e.vx,e.vy from lidar_pc l
                        join ego_pose e on l.ego_pose_token=e.token order by l.timestamp,l.token"""
                ):
                    ls = tags.get(token, [])
                    key = token.hex()
                    good = ts >= start + 3000000 and ts <= end - 12000000
                    for t in ls:
                        if t not in previous or ts - previous[t][0] > 1000000:
                            groups.append([t, []])
                            group = groups[-1][1]
                        else:
                            group = previous[t][1]
                        group.append((len(records), good))
                        previous[t] = (ts, group)
                    records.append(
                        [
                            key,
                            i,
                            ts,
                            round(math.hypot(vx, vy) * 100),
                            ",".join(ls),
                            [],
                            tests.get(key, ""),
                        ]
                    )
                for t, group in groups:
                    valid = [idx for idx, good in group if good] or [idx for idx, _ in group]
                    records[valid[len(valid) // 2]][5].append(t)
                for r in records:
                    r[5] = ",".join(r[5])
                c.executemany("insert into frame values(?,?,?,?,?,?,?)", records)
                print(i + 1, city, len(records), len(tags), flush=True)
        c.commit()
    temp.replace(INDEX)


if __name__ == "__main__":
    build()
    from export_html import export

    export()
