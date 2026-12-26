"""Final-course plan editing and compilation; imports no ROS and sends no motion."""

import copy, json, math
from pathlib import Path

ROOT = Path(__file__).resolve().parent
DIRECTIONS = {"forward": (1, 0), "backward": (-1, 0), "left": (0, 1), "right": (0, -1)}


def corner_options(data):
    entry = data.get("entry_speed_mps", 0.19)
    hold = data.get("exit_hold_s", 0.20)
    if type(entry) not in (float, int) or not 0.03 <= entry <= 1.00:
        raise ValueError("入弯速度上限须为 0.03～1.00 m/s")
    if type(hold) not in (float, int) or not 0 <= hold <= 0.60:
        raise ValueError("出弯限速时间须为 0～0.60 s")
    return dict(entry_speed_mps=entry, exit_hold_s=hold)


def normalize(plan):
    if not isinstance(plan, dict):
        raise ValueError("计划应为对象")
    base = json.loads((ROOT / "config/default_plan.json").read_text(encoding="utf-8"))
    if plan.get("map_geometry_version") != base.get("map_geometry_version"):
        raise ValueError("地图已更新为上下错位、两次拐弯版本，请刷新网页后重新确认")
    if plan.get("waypoints") != base["waypoints"]:
        raise ValueError("路线顺序与已选择路线不同，请重新导入编号路线")
    if len(plan.get("segments", [])) != len(base["segments"]):
        raise ValueError("分段数量错误")
    clean = copy.deepcopy(base)
    clean.update(corner_options(plan))
    corner_speed = float(plan.get("corner_speed_mps", 0.10))
    if not math.isfinite(corner_speed) or not 0.03 <= corner_speed <= 1.00:
        raise ValueError("转弯速度须为0.03～1.00m/s")
    clean["corner_speed_mps"] = corner_speed
    trim = float(plan.get("straight_trim_deg", 0.0))
    if not math.isfinite(trim) or not -5 <= trim <= 5:
        raise ValueError("直行补偿须为-5～+5度（左正右负）")
    clean["straight_trim_deg"] = trim
    clean["geometry_confirmed"] = plan.get("geometry_confirmed") is True
    for i, (raw, leg) in enumerate(zip(plan["segments"], clean["segments"])):
        if (raw.get("from"), raw.get("to")) != (leg["from"], leg["to"]):
            raise ValueError("途经点被改动")
        direction = raw.get("direction")
        if direction is not None and direction not in DIRECTIONS:
            raise ValueError("第%d段方向错误" % (i + 1))
        distance = raw.get("distance_m")
        if distance is not None:
            if isinstance(distance, bool):
                raise ValueError("距离不能是布尔值")
            distance = float(distance)
            if not math.isfinite(distance) or not 0.031 <= distance <= 6:
                raise ValueError("第%d段距离须为0.031～6m" % (i + 1))
        if isinstance(raw.get("speed_mps"), bool):
            raise ValueError("速度不能是布尔值")
        speed = float(raw.get("speed_mps", 0.2))
        if not math.isfinite(speed) or not 0.02 <= speed <= 1.0:
            raise ValueError("第%d段速度须为0.02～1.00m/s" % (i + 1))
        leg.update(
            direction=direction,
            distance_m=distance,
            speed_mps=speed,
            confirmed=raw.get("confirmed") is True,
        )
    return clean


def compile_route(plan, count=None):
    p = normalize(plan)
    if not p["geometry_confirmed"]:
        raise ValueError("请先确认初始朝向、两图朝向和红锥桶经过位置")
    count = len(p["segments"]) if count is None else count
    if (
        isinstance(count, bool)
        or not isinstance(count, int)
        or not 1 <= count <= len(p["segments"])
    ):
        raise ValueError("执行段数错误")
    legs = []
    position = [0.0, 0.0]
    for i, leg in enumerate(p["segments"][:count]):
        if leg["direction"] not in DIRECTIONS or leg["distance_m"] is None:
            raise ValueError("第%d段通道方向/距离尚未填写" % (i + 1))
        if not leg["confirmed"]:
            raise ValueError("第%d段距离和方向尚未现场确认" % (i + 1))
        dx, dy = DIRECTIONS[leg["direction"]]
        length = leg["distance_m"]
        end = [position[0] + dx * length, position[1] + dy * length]
        legs.append(
            {
                "name": leg["from"] + "_" + leg["to"],
                "start": position[:],
                "end": end[:],
                "length_m": length,
                "speed_mps": leg["speed_mps"],
                "target_nearby": leg["target_nearby"],
            }
        )
        position = end
    return {
        "meta": {
            **corner_options(p),
            "name": "final_dual_map",
            "frame": "start_local",
            "corner_speed_mps": p["corner_speed_mps"],
            "straight_trim_deg": p["straight_trim_deg"],
            "require_return_to_origin": False,
            "body_len_m": 0.322,
            "body_wid_m": 0.22,
            "lane_width_m": 0.4,
            "safety_margin_m": 0.02,
            "garage_len_m": 0.45,
            "garage_wid_m": 0.4,
        },
        "segments": legs,
        "lab4_execution": {
            "lengths_m": [l["length_m"] for l in legs],
            "speeds_mps": [l["speed_mps"] for l in legs],
        },
        "final_course": {
            "selected_count": count,
            "total_count": len(p["segments"]),
            "all_requested": count == len(p["segments"]),
            "source_plan": p,
            "pose_warning": "IMU and chassis velocity dead reckoning, not independent localization; targets are operator-confirmed pass-near points, not detected objects",
        },
    }
