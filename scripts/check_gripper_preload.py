"""Operator-supervised single write to motor 6. A position write may turn torque on."""

import json
import signal
import sys
import time
from threading import Event

from preview_joints import load_mapping
from readonly_feedback import open_feedback
from simtoreal import FEEDBACK_CONFIG, MAPPING, SO101PickPlaceEnv, snapshot, validate_follower


JAW = "gripper"
FOLLOWER = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B91044481-if00"


def verify_hardware(bus):
    validate_follower(bus)
    if bus.port != FOLLOWER or bus.motors[JAW].id != 6:
        raise RuntimeError("Unexpected follower or gripper")
    for register, expected in (("Firmware_Major_Version", 3), ("Firmware_Minor_Version", 10),
                               ("Min_Position_Limit", 1553), ("Max_Position_Limit", 2994),
                               ("Torque_Limit", 500)):
        if bus.read(register, JAW, normalize=False) != expected:
            raise RuntimeError(f"Unexpected gripper {register}")


def probe(bus, stop):
    # Do not use the estimated angle map for this operation. Require a stationary,
    # partly open jaw and sample raw ticks immediately before the single write.
    verify_hardware(bus)
    samples = []
    for _ in range(10):
        if stop.wait(0.03):
            raise RuntimeError("Cancelled")
        actual, stored, _ = snapshot(bus)
        samples.append(actual[JAW])
    if min(samples) < 1850 or max(samples) > 2100 or max(samples) - min(samples) > 2:
        raise RuntimeError("Gripper must be stationary and partly open (1850-2100 ticks)")
    if stored[JAW] != 0:
        raise RuntimeError("Not a zero-goal start. No write performed.")
    start = time.monotonic()
    goal = bus.read("Present_Position", JAW, normalize=False)
    if (not 1850 <= goal <= 2100 or max(abs(goal - p) for p in samples) > 2
            or time.monotonic() - start > 0.01 or stop.is_set()):
        raise RuntimeError("Cancelled or last gripper sample changed or was delayed")
    try:
        bus.write("Goal_Position", JAW, goal, normalize=False)
        torque = bus.read("Torque_Enable", JAW, normalize=False)
    finally:
        try:
            bus.write("Torque_Enable", JAW, 0, normalize=False)
            if bus.read("Torque_Enable", JAW, normalize=False) != 0:
                raise RuntimeError("Gripper torque still enabled")
        except Exception as exc:
            raise RuntimeError("无法确认 6 号扭矩关闭，立即切断电机电源！") from exc
        print("6 号扭矩已读回确认关闭。", flush=True)
    print(f"写入后首次 Torque_Enable={torque}；目标={goal} ticks。")
    actual, stored, _ = snapshot(bus)
    if torque not in (0, 1) or stored[JAW] != goal or abs(actual[JAW] - goal) > 2:
        raise RuntimeError(f"Check failed: position={actual[JAW]}, stored={stored[JAW]}")
    print(f"六轴扭矩全关。6 号当前={actual[JAW]}，目标={stored[JAW]}。")
    print("观察到写目标后扭矩开启。" if torque else "首次读回为关，不能排除瞬时使能。")


def main():
    if not sys.stdin.isatty() or json.loads(FEEDBACK_CONFIG.read_text())["follower_port"] != FOLLOWER:
        raise SystemExit("Use the local terminal and the configured follower.")
    print("仅 6 号：将实测当前位置写入目标一次。可能瞬间上扭矩、夹爪移动！")
    print("支撑好从臂，夹爪半开且无物，手和线缆远离夹口。确保可立即切断电源。")
    if input("现场确认后输入 TEST6 并回车，其他输入取消：").strip() != "TEST6":
        return
    stop = Event()
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: stop.set())
    env = SO101PickPlaceEnv()
    try:
        with open_feedback(FEEDBACK_CONFIG, load_mapping(env.model, MAPPING)) as bus:
            probe(bus, stop)
    finally:
        env.close()


if __name__ == "__main__":
    main()
