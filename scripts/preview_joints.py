"""Preview MuJoCo actuator targets against a draft SO101 joint map."""

import argparse
from contextlib import nullcontext
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys
import time

import mujoco
import numpy as np

from readonly_feedback import FEEDBACK_HZ, open_feedback, read_angles, verify_rate
from so101_pick_place_env import SO101PickPlaceEnv

CONFIG = Path(__file__).resolve().parents[1] / "config/joints.preview.json"


@dataclass(frozen=True)
class Target:
    actuator: str
    motor_id: int
    sim_deg: float
    mapped_deg: float
    preview_deg: float
    limited: bool


def load_mapping(model, path):
    config = json.loads(path.read_text(encoding="utf-8"))
    rows = config["joints"]
    names = [model.actuator(i).name for i in range(model.nu)]
    if config["units"] != "deg" or sorted(row["actuator"] for row in rows) != sorted(names):
        raise ValueError("Expected one mapping in degrees per MuJoCo actuator")
    if sorted(row["motor_id"] for row in rows) != list(range(1, 7)):
        raise ValueError("Expected motor IDs 1 through 6 exactly once")
    for row in rows:
        name = row["actuator"]
        lo, hi = row["limits_deg"]
        if not all(map(math.isfinite, (lo, hi))) or lo >= hi:
            raise ValueError(f"{name}: invalid preview limits")
        if name == "gripper":
            points = np.asarray(row["points_deg"], dtype=float)
            if points.shape != (3, 2) or not np.isfinite(points).all():
                raise ValueError("gripper: expected three finite [sim, real] pairs")
            delta = np.diff(points, axis=0)
            if not (delta[:, 0] > 0).all() or not (
                (delta[:, 1] > 0).all() or (delta[:, 1] < 0).all()
            ):
                raise ValueError("gripper: sim inputs must increase and real angles must be monotonic")
        else:
            direction, scale, offset = row["direction"], row["scale"], row["offset_deg"]
            if direction not in (-1, 1) or not all(map(math.isfinite, (scale, offset))) or scale <= 0:
                raise ValueError(f"{name}: invalid direction, scale or offset")
    return sorted(rows, key=lambda row: row["motor_id"])


def convert_targets(model, controls, rows):
    targets = []
    for row in rows:
        name = row["actuator"]
        sim_deg = math.degrees(controls[model.actuator(name).id])
        if not math.isfinite(sim_deg):
            raise ValueError(f"{name}: non-finite actuator target")
        if name == "gripper":
            sim_points, real_points = zip(*row["points_deg"])
            mapped = float(np.interp(sim_deg, sim_points, real_points))
            at_endpoint = not sim_points[0] <= sim_deg <= sim_points[-1]
        else:
            mapped = row["direction"] * row["scale"] * sim_deg + row["offset_deg"]
            at_endpoint = False
        lo, hi = row["limits_deg"]
        preview = min(max(mapped, lo), hi)
        targets.append(Target(name, row["motor_id"], sim_deg, mapped, preview,
                              at_endpoint or preview != mapped))
    return targets


def align_virtual_pose(env, rows, angles):
    boundary = []
    model, data = env.model, env.data
    for row in rows:
        name = row["actuator"]
        angle = angles[name]
        if name == "gripper":
            points = sorted(row["points_deg"], key=lambda pair: pair[1])
            sim_points, real_points = zip(*points)
            sim_deg = float(np.interp(angle, real_points, sim_points))
            if not real_points[0] <= angle <= real_points[-1]:
                boundary.append(name)
        else:
            sim_deg = (angle - row["offset_deg"]) / (row["direction"] * row["scale"])
        actuator = model.actuator(name).id
        radians = math.radians(sim_deg)
        bounded = float(np.clip(radians, *model.actuator_ctrlrange[actuator]))
        if abs(bounded - radians) > 1e-5 and name not in boundary:
            boundary.append(name)
        data.ctrl[actuator] = bounded
        joint_id = model.actuator_trnid[actuator, 0]
        data.qpos[model.jnt_qposadr[joint_id]] = bounded
    mujoco.mj_forward(model, data)
    return boundary


def print_targets(targets, angles=None, boundary=()):
    header = f"{'ID':>2}  {'Joint':<14} {'Sim (deg)':>10} {'Mapped':>9} {'Preview':>9}  Limit"
    mode = "SIM ONLY" if angles is None else "FOLLOWER READ ONLY | Torque OFF (6/6)"
    display = [f"{mode} | Draft mapping | Degrees",
               "Use the Control sliders on the right of the MuJoCo viewer."]
    if angles is not None:
        header += "       Actual"
        display.append("Startup alignment at boundary: " + (", ".join(boundary) or "-"))
    display.extend(("", header))
    for t in targets:
        line = (f"{t.motor_id:>2}  {t.actuator:<14} {t.sim_deg:>10.2f} "
                f"{t.mapped_deg:>9.2f} {t.preview_deg:>9.2f}  {'CLAMPED' if t.limited else '-':<7}")
        if angles is not None:
            line += f"  {angles[t.actuator]:>9.2f}"
        display.append(line.rstrip())
    prefix = "\033[H\033[J" if sys.stdout.isatty() else ""
    print(prefix + "\n".join(display), flush=True)


def run_viewer(env, rows, bus):
    import mujoco.viewer as viewer_api

    angles = read_angles(bus) if bus is not None else None
    boundary = align_virtual_pose(env, rows, angles) if angles is not None else ()
    previous = None
    next_display = next_read = 0.0
    with viewer_api.launch_passive(env.model, env.data) as viewer:
        while viewer.is_running():
            start = time.monotonic()
            viewer.sync()
            if bus is not None and start >= next_read:
                angles = read_angles(bus)
                next_read = start + 1 / FEEDBACK_HZ
            if start >= next_display:
                targets = convert_targets(env.model, env.data.ctrl, rows)
                display = (targets, angles)
                if display != previous:
                    print_targets(targets, angles, boundary)
                    previous = display
                next_display = start + 0.10
            with viewer.lock():
                mujoco.mj_step(env.model, env.data)
            time.sleep(max(0.0, env.model.opt.timestep - (time.monotonic() - start)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG)
    parser.add_argument("--feedback-config", type=Path, help="Enable read-only follower feedback")
    parser.add_argument("--feedback-check", type=int, metavar="SECONDS",
                        help="Measure read-only feedback at 30 Hz without opening the viewer")
    args = parser.parse_args()
    if args.feedback_check is not None and (args.feedback_config is None or args.feedback_check < 1):
        parser.error("--feedback-check needs a positive duration and --feedback-config")
    env = SO101PickPlaceEnv()
    try:
        rows = load_mapping(env.model, args.config)
        connection = open_feedback(args.feedback_config, rows) if args.feedback_config else nullcontext()
        with connection as bus:
            if args.feedback_check:
                verify_rate(bus, args.feedback_check)
            else:
                run_viewer(env, rows, bus)
    finally:
        env.close()


if __name__ == "__main__":
    main()
