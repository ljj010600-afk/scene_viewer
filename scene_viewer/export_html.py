"""Bundle all selectable frames into one offline catalog. No web server or CDN."""

import struct
import base64
import json
from contextlib import closing
from library import ro, HERE, INDEX, LABELS, CITIES, RESULTS


def export():
    with closing(ro(INDEX)) as c:
        logs = [
            (r["log"], CITIES[r["city"]], (r["end"] - r["start"]) / 1e6)
            for r in c.execute("select * from logs order by id")
        ]
        keys = list(LABELS)
        assert len(keys) < 128 and len(logs) < 256
        by_key = {k: i for i, k in enumerate(keys)}
        data = bytearray()
        sql = "select token,lid,ts-start,speed,tags,reps,test from frame join logs on frame.lid=logs.id order by frame.rowid"
        for token, lid, us, speed, tags, reps, test in c.execute(sql):
            tt = tags.split(",") if tags else ["unlabelled"]
            rep = set(reps.split(","))
            data.extend(
                struct.pack(
                    "<8sBIHBB", bytes.fromhex(token), lid, us, speed, len(tt), by_key.get(test, 255)
                )
            )
            data.extend(by_key[t] + 128 * (t in rep) for t in tt)
        template = (HERE / "catalog_template.html").read_text()
        html = template.replace(
            "__LABELS__", json.dumps([[k, *LABELS[k]] for k in keys], ensure_ascii=False)
        )
        html = html.replace("__LOGS__", json.dumps(logs, ensure_ascii=False)).replace(
            "__BINARY__", base64.b64encode(data).decode()
        )
        out = RESULTS / "nuPlan_Mini_场景分类清单.html"
        out.write_text(html)
        print(out)


if __name__ == "__main__":
    export()
