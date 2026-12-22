"""Read-only live guide for manually aligning the SO101 follower."""

import argparse
import math
import sys
import time
from pathlib import Path

from preview_joints import CONFIG, load_mapping
from readonly_feedback import open_feedback
from single_joint_trial import (
    ALL_JOINTS,
    ARM_JOINTS,
    ARM_GOAL_TOLERANCE_TICKS,
    startup_bounds,
    WRIST_PAIR,
    FEEDBACK_CONFIG,
    HOME_TOLERANCE_TICKS,
    TICKS_PER_DEGREE,
    gripper_home,
    home_targets,
)
from so101_pick_place_env import SO101PickPlaceEnv


def read_positions(bus):
    torque = bus.sync_read("Torque_Enable", normalize=False)
    if set(torque) != set(bus.motors) or any(torque.values()):
        raise RuntimeError(f"手动复位向导要求六轴扭矩全关，当前状态：{torque}")
    status = bus.sync_read("Status", normalize=False)
    if set(status) != set(bus.motors) or any(status.values()):
        raise RuntimeError(f"检测到电机故障状态：{status}")
    positions = bus.sync_read("Present_Position", normalize=False)
    if set(positions) != set(bus.motors):
        raise RuntimeError(f"位置反馈不完整：{positions}")
    return positions


def snapshot(bus, homes, gripper):
    positions = read_positions(bus)
    rows = []
    arm_ready = True
    for joint in ARM_JOINTS:
        target, midpoint, low, high = homes[joint]
        actual = positions[joint]
        angle = (actual - midpoint) / TICKS_PER_DEGREE
        cal = bus.calibration[joint]
        if not cal.range_min <= actual <= cal.range_max:
            state = "超出校准范围"
            arm_ready = False
        elif low <= angle <= high:
            state = "READY"
        else:
            state = "手动移入区间"
            arm_ready = False
        rows.append((bus.motors[joint].id, joint, angle, low, high, state))

    gripper_ready = False
    gripper_actual = positions["gripper"]
    if gripper is None:
        rows.append((6, "gripper", gripper_actual, None, None, "尚未记录MuJoCo默认开合度"))
    else:
        target, midpoint, _, _ = gripper
        error = abs(gripper_actual - target)
        gripper_ready = error <= HOME_TOLERANCE_TICKS
        angle = (gripper_actual - midpoint) / TICKS_PER_DEGREE
        home_angle = (target - midpoint) / TICKS_PER_DEGREE
        state = "READY" if gripper_ready else "手动调整夹爪开合度"
        rows.append((6, "gripper", angle, home_angle, None, state))
    return rows, arm_ready, gripper_ready


def print_screen(rows, arm_ready, gripper_ready, interval):
    if sys.stdout.isatty():
        print("\033[2J\033[H", end="")
    print("SO101 手动复位向导 | 只读模式：不写目标、不使能扭矩", flush=True)
    print("从臂先扶稳；扭矩关闭时，轻柔手动移动需要调整的关节。Ctrl+C 退出。")
    print()
    print(f"{'ID':>2}  {'关节':<14} {'当前位置':>12}  {'启动区间 / 默认目标':<27} 状态")
    print("-" * 88)
    for motor_id, joint, angle, low, high, state in rows:
        if motor_id == 6:
            current = f"{angle:8d} ticks" if low is None else f"{angle:8.2f} deg"
            desired = "未记录" if low is None else f"{low:+.2f} deg"
        else:
            current = f"{angle:+8.2f} deg"
            desired = f"[{low:+.1f}, {high:+.1f}] deg"
        print(f"{motor_id:2d}  {joint:<14} {current:>12}  {desired:<27} {state}")
    print()
    print("机械臂启动区间：" + ("READY" if arm_ready else "尚未就绪"))
    if gripper_ready:
        print("MuJoCo 默认夹爪开合度：READY")
        print("FULL HOME READY")
    else:
        print("MuJoCo 默认夹爪开合度：尚未就绪")
    print(f"刷新间隔 {interval:.1f} 秒；窗口保持打开会持续更新。", flush=True)


def print_stored_goal_screen(bus, wrist_pair=False, *, auto_continue=False, six_axis=False):
    positions = read_positions(bus)
    goals = bus.sync_read("Goal_Position", normalize=False)
    modes = bus.sync_read("Operating_Mode", normalize=False)
    ready = True
    title = "六轴联动对齐" if six_axis else "5、6 号对照" if wrist_pair else "五轴再使能对照"
    joints = ALL_JOINTS if six_axis else WRIST_PAIR if wrist_pair else ARM_JOINTS
    lines = [
        "SO101 " + title + " | 只读，六轴扭矩关闭",
        "工位支撑好从臂。只在扭矩关闭时轻柔调整，遇到阻力不要硬推。",
        "单位：位置刻度 (ticks)。偏差 = 当前 - 已存目标。",
        "",
        " ID  Joint             Current   Stored     Delta   Status",
    ]
    for joint in joints:
        actual, goal = positions[joint], goals[joint]
        cal = bus.calibration[joint]
        delta = actual - goal
        start_low, start_high = startup_bounds(joint, cal)
        low = max(start_low, goal - ARM_GOAL_TOLERANCE_TICKS)
        high = min(start_high, goal + ARM_GOAL_TOLERANCE_TICKS)
        if not start_low <= goal <= start_high:
            state = "目标超出启动范围；不要追这个值"
        elif not cal.range_min <= actual <= cal.range_max:
            state = "当前位置超出校准范围"
        elif modes.get(joint) != 0:
            state = "非位置模式"
        else:
            state = "OK" if low <= actual <= high else "需对齐"
            if low > high:
                state = "无可用区间；停止调整"
        ready &= state == "OK"
        lines.append(
            f"{bus.motors[joint].id:3d}  {joint:14s}  {actual:8d} {goal:8d} {delta:+9d}   {state}"
        )
        if (wrist_pair or six_axis) and state in ("OK", "需对齐"):
            lines.append(f"     允许区间：{low} 至 {high} 刻度")
    lines.extend(("", "READY：位置已在允许误差内。" if ready else "WAIT：检查未对齐的关节。",
                  "请保持姿态稳定，双手离开夹爪。" if auto_continue else "到 READY 后按 Ctrl+C 退出以释放串口。"))
    prefix = "\033[2J\033[H" if sys.stdout.isatty() else ""
    print(prefix + "\n".join(lines), flush=True)
    return ready


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--feedback-config", type=Path, default=FEEDBACK_CONFIG)
    parser.add_argument("--interval", type=float, default=0.5, help="refresh period in seconds")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--stored-goals", action="store_true",
                        help="compare five-axis positions with existing motor goals before rearming")
    mode.add_argument("--wrist-pair", action="store_true", help="check only motors 5 and 6 for round 3")
    args = parser.parse_args()
    if not math.isfinite(args.interval) or args.interval < 0.2:
        parser.error("--interval must be at least 0.2 seconds")

    env = SO101PickPlaceEnv()
    try:
        rows = load_mapping(env.model, CONFIG)
        with open_feedback(args.feedback_config, rows) as bus:
            if not (args.stored_goals or args.wrist_pair):
                homes = home_targets(env, rows, bus)
                gripper = gripper_home(env, bus, args.feedback_config)
            try:
                while True:
                    if args.stored_goals or args.wrist_pair:
                        print_stored_goal_screen(bus, args.wrist_pair)
                    else:
                        screen = snapshot(bus, homes, gripper)
                        print_screen(*screen, args.interval)
                    time.sleep(args.interval)
            except KeyboardInterrupt:
                print("\n已退出；向导未下发任何关节目标。", flush=True)
    finally:
        env.close()


if __name__ == "__main__":
    main()
