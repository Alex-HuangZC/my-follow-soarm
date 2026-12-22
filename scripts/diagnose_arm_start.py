"""One-shot first-read diagnosis for the five-axis follow mode."""

import signal
from threading import Event

from arm_start_trace import print_arm_trace, trace_arm_start
from preview_joints import CONFIG, load_mapping
from readonly_feedback import open_feedback
from single_joint_trial import ARM_JOINTS, FEEDBACK_CONFIG, armed_joints, check_stored_goals, read_pose
from so101_pick_place_env import SO101PickPlaceEnv


def diagnose(bus, origins, stop):
    events = ()
    error = None
    try:
        with trace_arm_start(bus, ARM_JOINTS) as events:
            with armed_joints(bus, ARM_JOINTS, origins, stop):
                if not stop.is_set():
                    bus.sync_read("Present_Voltage", normalize=False)
    except (ConnectionError, RuntimeError) as exc:
        error = exc
        print(f"TEST ERROR: {exc}", flush=True)

    states = {}
    for joint, motor in sorted(bus.motors.items(), key=lambda pair: pair[1].id):
        try:
            states[motor.id] = bus.read("Torque_Enable", joint, normalize=False)
        except (ConnectionError, RuntimeError) as exc:
            states[motor.id] = str(exc)
    off = len(states) == 6 and all(value == 0 for value in states.values())
    print(f"FINAL torque by ID: {states}", flush=True)
    if not off:
        print("TORQUE OFF UNCONFIRMED: cut motor power at the workbench.", flush=True)
    print_arm_trace(events)
    if error is None and off:
        print("PASS: first bulk verification succeeded; all six motors are torque-off.", flush=True)
        return 0
    return 1


def main():
    env = SO101PickPlaceEnv()
    try:
        rows = load_mapping(env.model, CONFIG)
        with open_feedback(FEEDBACK_CONFIG, rows) as bus:
            origins = read_pose(bus, ())
            modes = bus.sync_read("Operating_Mode", normalize=False)
            if any(modes.get(joint) != 0 for joint in ARM_JOINTS):
                raise RuntimeError("All five arm motors must already be in position mode")
            goals = check_stored_goals(bus, ARM_JOINTS, origins)
            print(f"READY: torque off, verified five stored goals {goals}", flush=True)
        print("Secure and support the arm without touching it. Keep the area clear. "
              "Have motor power cutoff within reach. No motion targets will be sent.", flush=True)
        if input("Type ARM and press Enter for one brief torque test; any other input cancels: ").strip() != "ARM":
            print("Cancelled. No motor writes.")
            return 0
        stop = Event()
        handlers = {sig: signal.signal(sig, lambda *_: stop.set())
                    for sig in (signal.SIGINT, signal.SIGTERM)}
        try:
            with open_feedback(FEEDBACK_CONFIG, rows) as bus:
                modes = bus.sync_read("Operating_Mode", normalize=False)
                if any(modes.get(joint) != 0 for joint in ARM_JOINTS):
                    raise RuntimeError("Position mode changed; no torque enabled")
                return diagnose(bus, origins, stop)
        finally:
            for sig, handler in handlers.items():
                signal.signal(sig, handler)
    finally:
        env.close()


if __name__ == "__main__":
    raise SystemExit(main())
