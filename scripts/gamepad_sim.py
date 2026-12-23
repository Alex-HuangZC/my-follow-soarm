"""Run the independent DualSense-to-MuJoCo simulation application."""

import argparse
import math
from pathlib import Path
from threading import Event
import time

from inputs.gamepad import (
    GamepadMapper,
    LinuxJoystick,
    REQUIRED_AXES,
    RX,
    STICK_AXES,
    Z,
)
from so101_pick_place_env import SO101PickPlaceEnv


def inspect_controller(reader, seconds):
    deadline = time.monotonic() + seconds
    previous = None
    while (now := time.monotonic()) < deadline:
        reader.poll(now)
        display = (reader.status, tuple(sorted(reader.axes.items())),
                   tuple(i for i, pressed in sorted(reader.buttons.items()) if pressed))
        if display != previous:
            print(f"{display[0]} | axes={display[1]} | buttons={display[2]}", flush=True)
            previous = display
        time.sleep(0.05)


def run_simulation(reader, speed, stick_deadzone):
    import mujoco
    from mujoco import viewer as viewer_api

    env = SO101PickPlaceEnv()
    ids = env.actuator_ids
    reset = Event()

    def on_key(key):
        if key == ord("R"):
            reset.set()

    try:
        mapper = GamepadMapper(env.data.ctrl[ids], env.model.actuator_ctrlrange[ids],
                               speed, stick_deadzone)
        previous_time = time.monotonic()
        next_view = previous_time
        previous_status = None
        print("SIM ONLY: no follower connection.", flush=True)
        with viewer_api.launch_passive(env.model, env.data, key_callback=on_key) as viewer:
            while viewer.is_running():
                now = time.monotonic()
                axes = reader.poll(now)
                with viewer.lock():
                    if reset.is_set():
                        reset.clear()
                        env.reset()
                        mapper.reset(env.data.ctrl[ids])
                    env.data.ctrl[ids] = mapper.update(axes, now - previous_time)
                    mujoco.mj_step(env.model, env.data)
                previous_time = now
                if now >= next_view:
                    status = reader.status if axes is None else (
                        "WAIT NEUTRAL" if mapper.wait_for_neutral else "READY")
                    if status != previous_status:
                        print(f"SIM ONLY | {status}", flush=True)
                        viewer.set_texts((mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                                          "SO101 SIM ONLY", status))
                        previous_status = status
                    viewer.sync()
                    next_view = now + 1 / 60
                time.sleep(max(0, env.model.opt.timestep - (time.monotonic() - now)))
    finally:
        env.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", type=Path, help="Choose a Linux joystick path, e.g. /dev/input/js0")
    parser.add_argument("--inspect", type=float, metavar="SECONDS", help="Show axis codes and buttons without a viewer")
    parser.add_argument("--speed", type=float, default=0.9, help="Maximum joint target speed in rad/s")
    parser.add_argument("--deadzone", type=float, default=0.10)
    args = parser.parse_args()
    if not math.isfinite(args.speed) or args.speed <= 0 or not 0 <= args.deadzone < 1:
        parser.error("--speed must be positive and finite; --deadzone must be in [0, 1)")
    if args.inspect is not None and (not math.isfinite(args.inspect) or args.inspect <= 0):
        parser.error("--inspect must be positive and finite")
    reader = LinuxJoystick(args.device)
    try:
        if args.inspect is None:
            run_simulation(reader, args.speed, args.deadzone)
        else:
            inspect_controller(reader, args.inspect)
    except KeyboardInterrupt:
        pass
    finally:
        reader.close()


if __name__ == "__main__":
    main()
