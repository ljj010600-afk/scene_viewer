"""Render nuPlan log observations, not simulated or predicted trajectories."""

from functools import lru_cache
import math
import io
from pathlib import Path

import cv2
import numpy as np
import shapely
from PIL import Image, ImageDraw, ImageFont
from nuplan.common.maps.maps_datatypes import SemanticMapLayer as L
from library import LABELS, CITIES, scenario

cv2.setNumThreads(1)
W, H = 1920, 1080
MW = 1440
WHITE = (255, 255, 255)
INK = (25, 42, 60)
GREY = (78, 97, 117)
BORDER = (198, 210, 222)
TEAL = (0, 120, 115)
EGO = (255, 215, 0)
BLUE = (56, 133, 224)
ORANGE = (235, 91, 22)
LILAC = (156, 83, 205)
GOLD = (255, 185, 0)
LIGHTS = {"RED": (235, 46, 61), "GREEN": (13, 177, 83), "YELLOW": GOLD}
AA = cv2.LINE_AA
CALLOUTS = np.mgrid[12:MW-12:24, 12:H-36:24].reshape(2, -1).T


@lru_cache(None)
def font(size, bold=False, latin=False):
    name = (
        ("segoeuib.ttf" if bold else "segoeui.ttf")
        if latin
        else ("msyhbd.ttc" if bold else "msyh.ttc")
    )
    path = Path("/mnt/c/Windows/Fonts") / name
    return ImageFont.truetype(io.BytesIO(font_bytes(path)), size)


@lru_cache(None)
def font_bytes(path):
    return path.read_bytes()


def text(d, xy, s, size=24, color=INK, bold=False, latin=False, anchor="lt", limit=415):
    f = font(size, bold, latin)
    while f.getlength(s) > limit and size > 12:
        size -= 1
        f = font(size, bold, latin)
    d.text(xy, s, font=f, fill=color, anchor=anchor)


def box(b):
    return b.center.x, b.center.y, b.center.heading, b.length, b.width


def parts(g):
    if g.is_empty:
        return
    if hasattr(g, "geoms"):
        for sub in g.geoms:
            yield from parts(sub)
    else:
        yield g


class Film:
    def __init__(self, token, tag="", before=3, after=12, view_width=106, progress=lambda m: None):
        progress("Reading nuPlan log ...")
        self.scene, self.row = scenario(token, tag, before, after)
        s = self.scene
        self.scale = MW / float(view_width)
        n = s.get_number_of_iterations()
        if n < 2:
            raise ValueError("此时间窗没有足够的记录。请增加片段时长。")
        poses = []
        frames = []
        speeds = []
        times = []
        for i in range(n):
            if i % 20 == 0:
                progress(f"Reading frames   {i+1} / {n}")
            e = s.get_ego_state_at_iteration(i)
            poses.append(box(e.car_footprint))
            times.append(e.time_us)
            speeds.append(e.dynamic_car_state.rear_axle_velocity_2d.magnitude() * 3.6)
            actors = [
                (int(o.tracked_object_type), box(o.box))
                for o in s.get_tracked_objects_at_iteration(i).tracked_objects
            ]
            lights = {
                str(v.lane_connector_id): v.status.name
                for v in s.get_traffic_light_status_at_iteration(i)
            }
            frames.append((actors, lights))
        self.data = frames
        self.poses = np.array(poses)
        self.tokens = tuple(s._lidarpc_tokens)
        self.timestamps = np.asarray(times, dtype=np.int64)
        self.tag_index = self.tokens.index(self.row["token"])
        if times[self.tag_index] != self.row["ts"] or np.any(np.diff(self.timestamps) <= 0):
            raise ValueError("日志时间戳与索引不一致，请检查数据并重建清单。")
        self.times = (self.timestamps - times[0]) * 1e-6
        self.fractions = self.times / self.times[-1]
        self.speeds = np.array(speeds)
        self.n = n
        self.duration = self.times[-1] + s.database_interval
        progress("Drawing map ...")
        self.map_api = s.map_api
        self.make_map(0)
        self.panel = self.sidebar()

    def project(self, points):
        return np.rint(
            (np.asarray(points)[..., :2] - self.origin) * [self.scale, -self.scale]
        ).astype(np.int32)

    def make_map(self, i):
        # Cover a local run of frames; cap canvas memory even for long motorway logs.
        path = self.poses[i:, :2]
        k = 1
        while k < len(path) and np.max(np.abs(path[k] - path[0])) * self.scale < 1750:
            k += 1
        path = path[:k]
        bound = (np.array([MW, H]) * 0.5 + 15) / self.scale
        xmin, ymin = path.min(0) - bound
        xmax, ymax = path.max(0) + bound
        self.origin = [xmin, ymax]
        width, height = self.project([xmax, ymin]) + 1
        m = np.full((height, width, 3), WHITE, np.uint8)
        region = shapely.box(xmin, ymin, xmax, ymax)

        def layer(l):
            # Read the devkit GeoDataFrame once per layer, preserving holes in geometry.
            df = self.map_api._get_vector_map_layer(l)
            return df[df.geometry.intersects(region)]

        def poly(geom):
            return [self.project(r.coords) for r in [geom.exterior, *geom.interiors]]

        drive = shapely.union_all(shapely.make_valid(layer(L.DRIVABLE_AREA).geometry.to_numpy()))
        for g in parts(drive):
            if g.geom_type == "Polygon":
                cv2.fillPoly(m, poly(g), (232, 237, 242), AA)
        for geom in layer(L.LANE).geometry:
            for g in parts(geom):
                if g.geom_type == "Polygon":
                    cv2.polylines(m, poly(g), True, (122, 139, 157), 2, AA)
        for g in parts(drive):
            if g.geom_type == "Polygon":
                cv2.polylines(m, poly(g), True, (65, 81, 99), 2, AA)
        for geom in layer(L.CROSSWALK).geometry:
            for g in parts(geom):
                if g.geom_type != "Polygon":
                    continue
                rings = poly(g)
                cv2.fillPoly(m, rings, WHITE, AA)
                rect = np.asarray(g.minimum_rotated_rectangle.exterior.coords)
                axes = np.diff(rect[:3], axis=0)
                a, b = sorted(axes, key=np.linalg.norm, reverse=True)
                for t in np.arange(-0.5, 0.5, 0.8 / max(np.linalg.norm(a), 1)):
                    c = rect[:-1].mean(0) + a * t
                    for edge in parts(shapely.LineString([c - b, c + b]).intersection(g)):
                        if edge.geom_type == "LineString":
                            cv2.polylines(
                                m,
                                [self.project(edge.coords)],
                                False,
                                (143, 157, 171),
                                max(1, round(self.scale * 0.31)),
                                AA,
                            )
        self.signals = {}
        self.signal_paths = {}
        for r in layer(L.BASELINE_PATHS).itertuples():
            line = r.geometry
            if line.geom_type != "LineString" or line.length < 0.05:
                continue
            if math.isfinite(float(r.lane_connector_fid)):
                key = str(int(r.lane_connector_fid))
                self.signals[key] = self.project(line.coords[0])
                # Follow each connector so shared entrances can show separate states.
                distances = np.arange(0, line.length, 8 / self.scale)
                self.signal_paths[key] = self.project(shapely.get_coordinates(
                    shapely.line_interpolate_point(line, np.append(distances, line.length))
                ))
                continue
            for t in np.arange(5, line.length, 18):
                a = self.project(line.interpolate(t - 0.8).coords[0])
                b = self.project(line.interpolate(t).coords[0])
                cv2.arrowedLine(m, tuple(a), tuple(b), (87, 106, 127), 2, AA, tipLength=0.46)
        self.map = m
        self.path = self.project(self.poses[:, :2])

    def sidebar(self):
        canvas = Image.new("RGB", (W - MW, H), WHITE)
        d = ImageDraw.Draw(canvas)
        d.line((0, 0, 0, H), fill=BORDER, width=2)
        tag = self.scene.scenario_type

        def label(x, y, *a, **kw):
            text(d, (x, y), *a, **kw)

        label(36, 39, "nuPlan   /   MINI     •     LOG REPLAY", 20, TEAL, True, True)
        label(36, 96, LABELS[tag][1], 37, INK, True)
        label(36, 158, tag, 21, GREY, False, True)
        label(36, 207, CITIES[self.row["city"]] + "   ·   标签帧  " + self.row["token"], 21, INK)
        for y in (264, 568, 812):
            d.line((36, y, 444, y), fill=BORDER, width=2)
        label(36, 300, "自车速度", 23, GREY)
        label(255, 380, "km/h", 27, GREY, False, True)
        self.graph = np.column_stack(
            (38 + 402 * self.fractions, 526 - 74 * self.speeds / max(10, self.speeds.max()))
        ).astype(int)
        d.line((36, 529, 444, 529), fill=BORDER, width=1)
        d.line([tuple(v) for v in self.graph], fill=(160, 176, 191), width=3)
        label(36, 603, "画面内交通参与者", 23, GREY)
        for i, (name, col) in enumerate([("车辆", BLUE), ("行人", ORANGE), ("骑行者", LILAC)]):
            x = 36 + i * 142
            d.ellipse((x, 672, x + 14, 686), fill=col)
            label(x + 24, 667, name, 22, INK)
        for y, name in [(836, "自车与历史轨迹"), (880, "日志后续轨迹"), (924, "车道连接段信号")]:
            label(118, y, name, 22, INK)
        d.line((36, 849, 63, 849), fill=TEAL, width=4)
        d.rounded_rectangle((55, 837, 95, 861), 5, fill=EGO, outline=INK, width=2)
        for x in range(39, 90, 15):
            d.ellipse((x, 887, x + 6, 893), fill=TEAL)
        for i, col in enumerate(LIGHTS.values()):
            d.ellipse((36 + i * 20, 930, 50 + i * 20, 944), fill=col, outline=INK)

        return canvas

    def actor(self, view, b, t, zero):
        x, y, angle, length, width = b
        center = (np.array([x, y]) - self.origin) * [self.scale, -self.scale] - zero
        # Separating axes of the viewport and the unrounded oriented box.
        dx, dy = center - [MW / 2, H / 2]
        a, b = length * self.scale / 2, width * self.scale / 2
        c, s = math.cos(angle), math.sin(angle)
        if (
                abs(dx) >= MW/2 + abs(c)*a + abs(s)*b
                or abs(dy) >= H/2 + abs(s)*a + abs(c)*b
                or abs(dx*c - dy*s) >= a + MW/2*abs(c) + H/2*abs(s)
                or abs(dx*s + dy*c) >= b + MW/2*abs(s) + H/2*abs(c)):
            return False
        f = np.array([c, -s]) * a
        l = np.array([s, c]) * b

        def rect(start, end, side, color):
            p = np.rint(
                [
                    center + a * f + k * l
                    for a, k in [(start, side), (end, side), (end, -side), (start, -side)]
                ]
            ).astype(np.int32)
            cv2.fillConvexPoly(view, p, color, AA)

        col = {0: BLUE, 1: ORANGE, 2: LILAC, 7: EGO}.get(t, (180, 151, 125))
        if t in (0, 2, 7):
            rect(-1, 1, 1, INK)
            # Inset the paint, never enlarge the footprint for the outline.
            u, v = min(0.2, 1.5 / max(a, 1)), min(0.2, 1.5 / max(b, 1))
            rect(-1 + u, 1 - u, 1 - v, col)
            rect(-0.56, 0.5, 0.72, INK)
            rect(-0.39, 0.18, 0.69, col)
            rect(0.65, 0.79, 0.68, WHITE)
        else:
            rect(-1, 1, 1, col)
        return True

    def signal_markers(self, lights, zero):
        """Place one directional marker per visible, known connector state."""
        placed = []
        for key in sorted(lights):
            if key not in self.signals or lights[key] not in LIGHTS:
                continue
            origin = self.signals[key] - zero
            if not (0 <= origin[0] < MW and 0 <= origin[1] < H):
                continue
            path = self.signal_paths[key] - zero

            def available(x, y):
                if not (12 <= x < MW-12 and 12 <= y < H-36):
                    return False
                if (x < 392 and y < 101) or (x > MW-121 and y < 140):
                    return False
                if x < 80 + self.scale*10 and y > H-130:
                    return False
                if math.hypot(x-MW/2, y-H/2) < 3*self.scale+12:
                    return False
                return all((px-x)**2 + (py-y)**2 >= 24**2 for px, py in placed)

            # Prefer positions along the path. Fall back to a nearby callout at edges.
            for j, (x, y) in enumerate(path):
                if available(x, y):
                    break
            else:
                j = 0
                distances = np.sum((CALLOUTS - origin)**2, axis=1)
                x, y = next(p for p in CALLOUTS[np.argsort(distances)] if available(*p))
            placed.append((int(x), int(y)))
            # Exit heading distinguishes turns that begin in the same lane.
            direction = path[-1] - path[max(0, len(path)-6)]
            yield key, (int(x), int(y)), direction, path[:j+1]

    def draw_signals(self, view, lights, zero):
        markers = list(self.signal_markers(lights, zero))
        for key, point, _, path in markers:
            cv2.polylines(view, [np.vstack((path, point)).astype(np.int32)], False, INK, 2, AA)
        for key, point, direction, _ in markers:
            cv2.circle(view, point, 11, INK, -1, AA)
            cv2.circle(view, point, 9, LIGHTS[lights[key]], -1, AA)
            delta = np.rint(direction * 6 / max(1, np.linalg.norm(direction))).astype(int)
            cv2.arrowedLine(view, tuple(point-delta), tuple(point+delta), INK, 2, AA, tipLength=0.45)

    def frame(self, i):
        pos = self.path[i]
        zero = pos - [MW // 2, H // 2]
        if np.any(zero < 0) or np.any(zero + [MW, H] > self.map.shape[1::-1]):
            self.make_map(i)
            zero = self.path[i] - [MW // 2, H // 2]
        x, y = zero
        view = self.map[y : y + H, x : x + MW].copy()
        pts = self.path - zero
        cv2.polylines(view, [pts[: i + 1]], False, TEAL, 4, AA)
        prev = pts[i]
        for pt in pts[i + 1 :]:
            if np.linalg.norm(prev - pt) > 10:
                cv2.circle(view, tuple(pt), 3, TEAL, -1, AA)
                prev = pt
        actors, lights = self.data[i]
        counts = [0] * 8
        for t, b in actors:
            if self.actor(view, b, t, zero):
                counts[t] += 1
        self.draw_signals(view, lights, zero)
        self.actor(view, self.poses[i], 7, zero)
        image = Image.new("RGB", (W, H))
        image.paste(Image.fromarray(view))
        image.paste(self.panel, (MW, 0))
        d = ImageDraw.Draw(image)
        text(d, (1476, 978), f"当前帧    {self.tokens[i]}", 22, INK)
        text(d, (1476, 1021), f"时间戳    {self.timestamps[i]} μs", 21, GREY)
        text(d, (1476, 343), f"{self.speeds[i]:.1f}", 76, TEAL, True, True)
        if i:
            d.line([(v[0] + MW, v[1]) for v in self.graph[: i + 1]], fill=TEAL, width=4)
        px, py = self.graph[i]
        px += MW
        d.ellipse((px - 6, py - 6, px + 6, py + 6), fill=TEAL)
        for j, n in enumerate(counts[:3]):
            text(d, (1476 + 142 * j, 715), str(n), 45, INK, True, True)
        d.rounded_rectangle((28, 28, 380, 89), 14, fill=WHITE, outline=BORDER, width=2)
        text(
            d, (48, 46), f"{self.times[i]:05.2f}  /  {self.duration:05.2f} s", 24, INK, True, True
        )
        text(d, (266, 47), f"{i+1:03d} 帧", 21, GREY)
        d.rounded_rectangle((MW - 109, 28, MW - 27, 128), 15, fill=WHITE, outline=BORDER, width=2)
        text(d, (MW - 68, 42), "N", 22, INK, True, True, anchor="mt")
        d.polygon([(MW - 68, 70), (MW - 84, 113), (MW - 68, 103), (MW - 52, 113)], fill=INK)
        length = int(self.scale * 10)
        d.rounded_rectangle((30, H - 118, 68 + length, H - 49), 10, fill=WHITE, outline=BORDER, width=2)
        text(d, (49 + length // 2, H - 106), "10 m", 19, INK, False, True, anchor="mt")
        d.line(
            [(49, H - 81), (49, H - 70), (49 + length, H - 70), (49 + length, H - 81)],
            fill=INK,
            width=3,
        )
        d.rectangle((0, H - 8, MW, H), fill=BORDER)
        d.rectangle((0, H - 8, round((MW - 1) * self.fractions[i]), H), fill=TEAL)
        mark = round((MW - 1) * self.fractions[self.tag_index])
        d.polygon([(mark - 8, H - 24), (mark + 8, H - 24), (mark, H - 9)], fill=GOLD)
        return image
