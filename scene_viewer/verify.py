"""Local integration checks. Execute python verify.py in the nuplan environment."""

from contextlib import closing
from library import INDEX, LABELS, ro, scenario
import numpy as np
import shapely
from shapely.affinity import rotate
from render import Film, H, MW, LIGHTS


def verify_geometry():
    film = Film("f2ad1e638a4c5586", before=3, after=0.2)
    i = film.tokens.index("ad622f92f5025d66")
    zero = film.path[i] - [MW // 2, H // 2]
    view = np.zeros((H, MW, 3), dtype=np.uint8)
    xmin, ymax = film.origin + zero / [film.scale, -film.scale]
    viewport = shapely.box(xmin, ymax - H / film.scale, xmin + MW / film.scale, ymax)
    outside = 0
    for t, box in film.data[i][0]:
        x, y, heading, length, width = box
        bounds = shapely.box(x-length/2, y-width/2, x+length/2, y+width/2)
        polygon = rotate(bounds, heading, use_radians=True)
        visible = film.actor(view, box, t, zero)
        assert visible == (polygon.intersection(viewport).area > 0)
        px, py = film.project([x, y]) - zero
        if t == 1 and MW <= px < MW + 25 and 0 <= py < H and not visible:
            outside += 1
    assert outside > 0
    print("Checked viewport intersections", len(film.data[i][0]))

    film = Film("35a38e7529b453cc")
    assert film.tokens[0] == "41747ea33d71539e"
    zero = film.path[0] - [MW // 2, H // 2]
    lights = film.data[0][1]
    markers = {k: p for k, p, _, _ in film.signal_markers(lights, zero)}
    image = np.asarray(film.frame(0))
    for key, status in [("69433", "GREEN"), ("69591", "RED"), ("68970", "RED")]:
        x, y = markers[key]
        patch = image[y-9:y+10, x-9:x+10]
        assert (patch == LIGHTS[status]).all(axis=2).sum() > 30
    print("Shared entrance shows three distinct signals")


def verify():
    by_type = {}
    with closing(ro(INDEX)) as c:
        for r in c.execute("select token,reps from frame where reps!=''"):
            for tag in r["reps"].split(","):
                by_type.setdefault(tag, r["token"])
        assert set(by_type) == set(LABELS) - {"unlabelled"}
        probes = list(
            c.execute(
                """select f.token,f.test,l.city from frame f join logs l on l.id=f.lid
                                 where f.test!='' group by l.city"""
            )
        )
        edges = list(c.execute("select token,ts from frame where lid=0 order by ts"))
        empty = c.execute(
            "select token from frame where lid not in (select lid from frame where tags!='') limit 1"
        ).fetchone()[0]
    for tag, token in list(by_type.items()) + [
        ("unlabelled", empty),
        ("", edges[0][0]),
        ("", edges[-1][0]),
    ]:
        s, r = scenario(token, tag)
        n = s.get_number_of_iterations()
        assert 280 <= n <= 310, (token, n)
        assert token in s._lidarpc_tokens
        assert (
            s.get_time_point(0).time_us - 120000
            <= r["ts"]
            <= s.get_time_point(n - 1).time_us + 120000
        )
        assert s.initial_ego_state is not None
        assert s.get_tracked_objects_at_iteration(n // 2) is not None
    print("Read", len(by_type), "labels, an unlabelled log and both window boundaries")
    for token, tag, city in probes:
        f = Film(token, tag)
        for i in (0, f.n // 2, f.n - 1):
            assert f.frame(i).size == (1920, 1080)
        print("Rendered", city, token, tag, f.n)


if __name__ == "__main__":
    verify()
    verify_geometry()
