"""SO101 six-axis startup preview. The viewer never writes to the follower."""

import argparse
import math
from queue import Empty, SimpleQueue
import time

import mujoco

from preview_joints import CONFIG, align_virtual_pose, convert_targets, load_mapping
from readonly_feedback import open_feedback
from single_joint_trial import ARM_GOAL_TOLERANCE_TICKS, FEEDBACK_CONFIG, TICKS_PER_DEGREE, read_pose
from so101_pick_place_env import SO101PickPlaceEnv

MAPPING = CONFIG.with_name("gripper.preview.local.json")
JOINTS = SO101PickPlaceEnv.JOINTS


def validate_follower(bus):
    if {j: m.id for j, m in bus.motors.items()} != dict(zip(JOINTS, range(1, 7))):
        raise RuntimeError("Unexpected motor IDs")
    for register, expected in (("Model_Number", 777), ("Operating_Mode", 0)):
        values = bus.sync_read(register, normalize=False)
        if values != dict.fromkeys(JOINTS, expected):
            raise RuntimeError(f"Unexpected {register}: {values}")


def snapshot(bus):
    stored = bus.sync_read("Goal_Position", normalize=False)
    if set(stored) != set(JOINTS):
        raise RuntimeError("Incomplete goal feedback")
    actual = read_pose(bus, ())
    angles = {}
    for joint in JOINTS:
        cal = bus.calibration[joint]
        if not cal.range_min <= actual[joint] <= cal.range_max:
            raise RuntimeError(f"{joint}: position {actual[joint]} outside calibration")
        center = (cal.range_min + cal.range_max) / 2
        angles[joint] = (actual[joint] - center) / TICKS_PER_DEGREE
    return actual, stored, angles


def show_snapshot(actual, stored, boundary):
    print("SO101 | 只读预览 | 六轴扭矩关闭 | 单位: ticks")
    print(" ID  Joint            Actual   Old goal   Sim start   Difference")
    for index, j in enumerate(JOINTS, 1):
        diff = stored[j] - actual[j]
        tag = "CLAMPED" if j in boundary else ""
        if abs(diff) > ARM_GOAL_TOLERANCE_TICKS:
            tag += " OLD GOAL"
        start = "-" if j in boundary else str(actual[j])
        print(f"{index:3d}  {j:14s} {actual[j]:7d} {stored[j]:10d} {start:>11s} {diff:+12d} {tag}")
    print("Sim start 是仿真起点，未写入电机。OLD GOAL 表示旧目标偏差超过 17 刻度。", flush=True)


def set_controls(env, controls):
    # Kinematic preview: render the requested pose without gravity-induced drift.
    env.data.ctrl[:] = controls
    env.data.qpos[env.qpos_ids] = env.data.ctrl[env.actuator_ids]
    env.data.qvel[:] = 0
    mujoco.mj_forward(env.model, env.data)


def run_viewer(env, rows, bus, home):
    import mujoco.viewer as viewer_api

    commands = SimpleQueue()
    mirror = True
    origin = env.data.ctrl.copy()
    boundary = []
    with viewer_api.launch_passive(env.model, env.data, key_callback=commands.put,
                                   show_left_ui=False) as viewer:
        while viewer.is_running():
            started = time.monotonic()
            viewer.sync()
            actual, stored, angles = snapshot(bus)
            try:
                key = commands.get_nowait()
            except Empty:
                key = None
            if key == ord("S"):
                return
            with viewer.lock():
                if key == ord("M"):
                    mirror = True
                if mirror or key == ord("A"):
                    boundary = align_virtual_pose(env, rows, angles)
                    origin = env.data.ctrl.copy()
                if key == ord("A"):
                    mirror = False
                if key in (ord("H"), ord("R")):
                    mirror = False
                    set_controls(env, home if key == ord("H") else origin)
                elif not mirror:
                    set_controls(env, env.data.ctrl)
                targets = convert_targets(env.model, env.data.ctrl, rows)

            mode = "LIVE MIRROR" if mirror else "SIM ONLY"
            limits = [t.actuator for t in targets if t.limited or (mirror and t.actuator in boundary)]
            labels = ["SO101   " + mode, "ID / Joint"]
            values = ["TORQUE OFF  6/6", "Actual  |  Stored  |  Sim angle"]
            for t in targets:
                j = t.actuator
                labels.append(f"{t.motor_id}   {j}")
                values.append(f"{actual[j]}   |   {stored[j]}   |   {t.sim_deg:+.1f} deg")
            viewer.set_texts([
                (mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                 "\n".join(labels), "\n".join(values)),
                (mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT,
                 "READ ONLY   |   " + ("CLAMPED: " + ", ".join(limits) if limits else "Gripper: estimated"), ""),
            ])
            time.sleep(max(0, 1 / 20 - (time.monotonic() - started)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Print one read-only startup snapshot and exit")
    args = parser.parse_args()
    env = SO101PickPlaceEnv()
    try:
        rows = load_mapping(env.model, MAPPING)
        home = env.data.ctrl.copy()
        with open_feedback(FEEDBACK_CONFIG, rows) as bus:
            validate_follower(bus)
            actual, stored, angles = snapshot(bus)
            boundary = align_virtual_pose(env, rows, angles)
            show_snapshot(actual, stored, boundary)
            if not args.check:
                print("M 实时镜像 | A 仅仿真试滑 | R 仿真起点 | H 仿真默认姿态 | S 退出", flush=True)
                run_viewer(env, rows, bus, home)
    finally:
        env.close()


if __name__ == "__main__":
    main()
