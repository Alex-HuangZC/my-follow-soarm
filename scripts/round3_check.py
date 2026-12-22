"""Read-only alignment gate for the wrist or six-axis trial."""

import argparse
import time

from manual_reset_guide import print_stored_goal_screen
from preview_joints import CONFIG, load_mapping
from readonly_feedback import open_feedback
from single_joint_trial import (
    ALL_JOINTS, ARM_POSE_STABILITY_TICKS, FEEDBACK_CONFIG, WRIST_PAIR, ArmBlocked,
    check_stored_goals, read_pose, verify_wrist_pair,
)
from so101_pick_place_env import SO101PickPlaceEnv


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--six-axis", action="store_true")
    args = parser.parse_args()
    joints = ALL_JOINTS if args.six_axis else WRIST_PAIR
    env = SO101PickPlaceEnv()
    try:
        rows = load_mapping(env.model, CONFIG.with_name("gripper.preview.local.json"))
        with open_feedback(FEEDBACK_CONFIG, rows) as bus:
            verify_wrist_pair(bus, rows, joints)
            stable = 0
            while True:
                positions = read_pose(bus, ())
                if stable == 0:
                    reference = positions
                try:
                    check_stored_goals(bus, joints, reference)
                except ArmBlocked:
                    stable = 0
                else:
                    if any(abs(positions[j] - reference[j]) > ARM_POSE_STABILITY_TICKS for j in joints):
                        stable = 0
                    else:
                        stable += 1
                if not print_stored_goal_screen(bus, wrist_pair=not args.six_axis, auto_continue=True,
                                                six_axis=args.six_axis):
                    stable = 0
                print(f"稳定检查 {stable}/6，连续通过后进入 MuJoCo 等待按 A。Ctrl+C 取消本轮。", flush=True)
                if stable >= 6:
                    return
                time.sleep(0.2)
    finally:
        env.close()


if __name__ == "__main__":
    main()
