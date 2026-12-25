"""Offline mini catalog. The tables in nuPlan's source databases are read only."""

import os
import sqlite3
from contextlib import closing
from pathlib import Path

HERE = Path(__file__).resolve().parent
RESEARCH = HERE.parents[1]
DATA = Path(os.getenv("NUPLAN_DATA_ROOT", RESEARCH / "nuplan_data"))
MINI = DATA / "nuplan-v1.1/splits/mini"
MAPS = Path(os.getenv("NUPLAN_MAPS_ROOT", DATA / "maps"))
RESULTS = Path(os.getenv("NUPLAN_EXP_ROOT", RESEARCH / "results")) / "scene_viewer"
INDEX = RESULTS / "mini.sqlite"
CITIES = {
    "us-ma-boston": "波士顿",
    "sg-one-north": "新加坡",
    "us-nv-las-vegas-strip": "拉斯维加斯",
    "us-pa-pittsburgh-hazelwood": "匹兹堡",
}

LABELS = {}
for line in """
#换道与跟驰
changing_lane 换道
changing_lane_to_left 向左换道
changing_lane_to_right 向右换道
following_lane_with_lead 有前车跟驰
following_lane_with_slow_lead 跟随慢车
following_lane_without_lead 无前车沿道行驶
behind_long_vehicle 位于长车后方
#转弯
starting_left_turn 开始左转
starting_right_turn 开始右转
starting_high_speed_turn 开始高速转弯
starting_low_speed_turn 开始低速转弯
starting_protected_cross_turn 保护式转弯（跨越对向车流）
starting_protected_noncross_turn 保护式转弯（不跨越对向车流）
starting_unprotected_cross_turn 无保护转弯（跨越对向车流）
starting_unprotected_noncross_turn 无保护转弯（不跨越对向车流）
#路口与停止线
on_all_way_stop_intersection 位于各方向均需停车的路口
on_intersection 位于交叉口
on_traffic_light_intersection 位于信号灯路口
on_stopline_crosswalk 位于人行横道停止线
on_stopline_stop_sign 位于停车标志停止线
on_stopline_traffic_light 位于信号灯停止线
starting_straight_stop_sign_intersection_traversal 开始直行通过停车标志路口
starting_straight_traffic_light_intersection_traversal 开始直行通过信号灯路口
traversing_intersection 穿越交叉口
traversing_traffic_light_intersection 穿越信号灯路口
#行人、骑行者与人行横道
waiting_for_pedestrian_to_cross 等待行人通过
behind_bike 位于自行车后方
behind_pedestrian_on_driveable 在可行驶区域跟随行人
behind_pedestrian_on_pickup_dropoff 在接送区跟随行人
near_multiple_pedestrians 靠近多位行人
near_pedestrian_at_pickup_dropoff 靠近接送区行人
near_pedestrian_on_crosswalk 靠近人行横道上的行人
near_pedestrian_on_crosswalk_with_ego 自车与行人同处人行横道附近
traversing_crosswalk 通过人行横道
#加速
accelerating_at_crosswalk 人行横道处加速
accelerating_at_stop_sign 停车标志处加速
accelerating_at_stop_sign_no_crosswalk 停车标志处加速（无人行横道）
accelerating_at_traffic_light 信号灯处加速
accelerating_at_traffic_light_with_lead 信号灯处加速（有前车）
accelerating_at_traffic_light_without_lead 信号灯处加速（无前车）
#减速停车
stopping_at_crosswalk 人行横道处停车
stopping_at_stop_sign_no_crosswalk 停车标志处停车（无人行横道）
stopping_at_stop_sign_with_lead 停车标志处停车（有前车）
stopping_at_stop_sign_without_lead 停车标志处停车（无前车）
stopping_at_traffic_light_with_lead 信号灯前停车（有前车）
stopping_at_traffic_light_without_lead 信号灯前停车（无前车）
stopping_with_lead 跟随前车停车
#静止
stationary 自车静止
stationary_at_crosswalk 在人行横道处静止
stationary_at_traffic_light_with_lead 信号灯前静止（有前车）
stationary_at_traffic_light_without_lead 信号灯前静止（无前车）
stationary_in_traffic 车流中静止
#速度与横向运动
high_lateral_acceleration 较大横向加速度
high_magnitude_jerk 较大加加速度
high_magnitude_speed 较高车速
low_magnitude_speed 较低车速
medium_magnitude_speed 中等车速
#邻车与道路障碍物
near_barrier_on_driveable 靠近可行驶区域内的隔离设施
near_construction_zone_sign 靠近施工标志
near_high_speed_vehicle 靠近高速车辆
near_long_vehicle 靠近长车
near_multiple_vehicles 靠近多辆车
near_trafficcone_on_driveable 靠近可行驶区域内的锥桶
#特殊道路与接送区
on_carpark 位于停车场
on_pickup_dropoff 位于接送区
traversing_narrow_lane 通过狭窄车道
traversing_pickup_dropoff 穿过接送区
#未标注
unlabelled 未标注帧
""".strip().splitlines():
    if line.startswith("#"):
        group = line[1:]
    else:
        key, name = line.split(" ", 1)
        LABELS[key] = (group, name)


def ro(path):
    con = sqlite3.connect(path.resolve().as_uri() + "?mode=ro&immutable=1", uri=True)
    con.row_factory = sqlite3.Row
    return con


def find(token, tag=""):
    token = token.strip().lower()
    if not INDEX.exists():
        from build_catalog import build

        build()
    with closing(ro(INDEX)) as con:
        row = con.execute(
            "select f.*,l.* from frame f join logs l on f.lid=l.id where f.token=?", (token,)
        ).fetchone()
        if not row:
            raise ValueError(
                "未找到这个 token。请从本机 Mini 清单复制完整的 16 位 lidar_pc token。"
            )
        tags = row["tags"].split(",") if row["tags"] else ["unlabelled"]
        if tag and tag not in tags:
            raise ValueError("此帧的可用标签为 " + ", ".join(tags))
        return dict(row), tag or tags[0]


def scenario(token, tag="", before=3.0, after=12.0):
    from nuplan.planning.scenario_builder.nuplan_db.nuplan_scenario import NuPlanScenario
    from nuplan.planning.scenario_builder.nuplan_db.nuplan_scenario_utils import (
        ScenarioExtractionInfo,
    )
    from nuplan.common.actor_state.vehicle_parameters import get_pacifica_parameters

    row, tag = find(token, tag)
    if before < 0 or after <= 0 or before + after > 60:
        raise ValueError("请设置 0 到 60 秒内的片段，标签之后应大于 0 秒。")
    span = min(before + after, (row["end"] - row["start"]) / 1e6 + 0.05)
    # Shift the window at log boundaries so the selected tag remains visible.
    offset = max(
        (row["start"] - row["ts"]) / 1e6, min(-before, (row["end"] - row["ts"]) / 1e6 + 0.05 - span)
    )
    file = MINI / (row["log"] + ".db")
    if not file.is_file():
        raise FileNotFoundError(file)
    info = ScenarioExtractionInfo(tag, span, offset, 1.0)
    s = NuPlanScenario(
        str(MINI),
        str(file),
        row["token"],
        row["ts"],
        tag,
        str(MAPS),
        "nuplan-maps-v1.0",
        row["city"],
        info,
        get_pacifica_parameters(),
    )
    return s, row
