"""Collect raw jaw positions without writing any motor registers."""

import argparse
import json
import math
import statistics
import time
from datetime import datetime

from preview_joints import CONFIG, load_mapping
from readonly_feedback import open_feedback
from single_joint_trial import FEEDBACK_CONFIG, read_pose
from so101_pick_place_env import SO101PickPlaceEnv


def sample(bus):
    values = []
    for _ in range(10):
        values.append(read_pose(bus, ())["gripper"])
        time.sleep(0.035)
    if max(values) - min(values) > 5:
        raise ValueError(f"位置未稳定：{min(values)} 到 {max(values)}")
    return round(statistics.median(values))


def capture(bus, measure_mm=False):
    cal = bus.calibration["gripper"]
    if cal.id != 6:
        raise RuntimeError("夹爪电机不是 6 号")
    initial = read_pose(bus, ())["gripper"]
    print("6 号夹爪 | 只读采集 | 六轴扭矩关闭")
    print(f"当前 {initial} 刻度，校准区间 [{cal.range_min}, {cal.range_max}]。")
    print("支撑好从臂，夹爪内不放物体。遇到阻力不要硬推。输入 q 后回车取消。")
    points = {}
    gaps = {}
    steps = [
        ("closed", "轻轻合拢，不要挤压"),
        ("half", "张开到约一半开度"),
        ("open", "自然张开到可用最大开度，不要压机械限位"),
        ("half_repeat", "回到刚才的半开位置，复测一次"),
    ]
    if measure_mm:
        print("用尺在夹爪外侧测同一对爪尖内缘的距离，单位 mm，不把尺伸进夹爪。")
        steps = [
            ("closed", "轻轻合拢，不挤压"),
            ("open", "自然张开到可用最大开度，不要压机械限位"),
            ("half", "从张开方向缓慢合到"),
            ("half_repeat", "先轻轻合拢，再从合拢方向张开到"),
        ]
    for index, (key, label) in enumerate(steps, 1):
        measure = measure_mm and key in ("closed", "open")
        if measure_mm and not measure:
            label += f" {gaps['half']:.2f} mm"
        prompt = "输入实测开口毫米数后回车" if measure else "保持稳定后按回车"
        while True:
            read_pose(bus, ())
            answer = input(f"[{index}/4] {label}，{prompt}：").strip()
            if answer.lower() == "q":
                print("已取消，不保存。")
                return
            if measure:
                try:
                    gap = float(answer)
                except ValueError:
                    print("只输入毫米数，例如 0 或 55.5。")
                    continue
                if not math.isfinite(gap) or gap < 0 or (key == "open" and gap <= gaps["closed"]):
                    print("宽度必须非负，张开宽度必须大于合拢宽度。")
                    continue
            elif answer:
                print("到位后直接按回车，或输入 q 取消。")
                continue
            try:
                tick = sample(bus)
            except ValueError as exc:
                print(f"{exc}，请在原位置保持静止再测。")
                continue
            points[key] = tick
            if measure:
                gaps[key] = gap
                if key == "open":
                    gaps["half"] = (gaps["closed"] + gaps["open"]) / 2
            print(f"{key}: {tick} 刻度")
            break
    c, h, o, h2 = (points[k] for k in ("closed", "half", "open", "half_repeat"))
    report = {
        "motor_id": cal.id,
        "port": json.loads(FEEDBACK_CONFIG.read_text())["follower_port"],
        "homing_offset": cal.homing_offset,
        "range_min": cal.range_min, "range_max": cal.range_max,
        "raw_ticks": points,
        "within_calibration": all(cal.range_min <= v <= cal.range_max for v in points.values()),
        "halves_between_endpoints": all(min(c, o) < v < max(c, o) for v in (h, h2)),
        "half_repeat_diff_ticks": abs(h2 - h),
        "verified_for_motion": False,
    }
    if measure_mm:
        report["reference_gaps_mm"] = gaps
    folder = CONFIG.parents[1] / "outputs"
    folder.mkdir(exist_ok=True)
    path = folder / f"gripper-points-{datetime.now():%Y%m%d-%H%M%S}.json"
    with path.open("x", encoding="utf-8") as out:
        json.dump(report, out, indent=2)
    print(f"采集完成，半开复测相差 {abs(h2 - h)} 刻度。原始记录：{path}")
    print("尚未写入控制映射。请保留半开姿态，等待核对。")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--measure-mm", action="store_true", help="use measured jaw gaps for the midpoint")
    args = parser.parse_args()
    env = SO101PickPlaceEnv()
    try:
        with open_feedback(FEEDBACK_CONFIG, load_mapping(env.model, CONFIG)) as bus:
            capture(bus, args.measure_mm)
    finally:
        env.close()


if __name__ == "__main__":
    main()
