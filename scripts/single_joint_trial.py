"""Bounded single-joint follow test for the SO101 follower."""

import argparse
import copy
from contextlib import ExitStack, contextmanager
import json
import math
from pathlib import Path
import signal
from threading import Event
import time

import mujoco

from arm_start_trace import print_arm_trace, trace_arm_start
from inputs.gamepad import GamepadMapper, LinuxJoystick, is_neutral, valid_axes
from preview_joints import CONFIG, align_virtual_pose, convert_targets, load_mapping
from readonly_feedback import FEEDBACK_HZ, open_feedback, read_angles
from so101_pick_place_env import SO101PickPlaceEnv

ARM_JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
WRIST_PAIR = ("wrist_roll", "gripper")
ALL_JOINTS = (*ARM_JOINTS, "gripper")
TICKS_PER_DEGREE = 4095 / 360
ARM_GOAL_TOLERANCE_TICKS = math.floor(1.5 * TICKS_PER_DEGREE)
ARM_POSE_STABILITY_TICKS = 2
TRAVEL_TICKS = math.floor(3 * TICKS_PER_DEGREE)
MAX_DRIFT_TICKS = math.floor(5 * TICKS_PER_DEGREE)
TRIAL_TRAVEL_TICKS = math.floor(10 * TICKS_PER_DEGREE)
TRIAL_STEP_TICKS = 4
JAW_TRAVEL_TICKS = math.floor(5 * TICKS_PER_DEGREE)
EXTENDED_TRAVEL_TICKS = math.floor(15 * TICKS_PER_DEGREE)
WIDE_TRAVEL_TICKS = math.floor(30 * TICKS_PER_DEGREE)
JAW_STEP_TICKS = 2
SIX_AXIS_HZ = 60
GAMEPAD_LIVE_SPEED = 0.18
FOLLOW_HOLD_TICKS = 51
FOLLOW_RESUME_TICKS = 45
FOLLOW_HARD_TICKS = FOLLOW_HOLD_TICKS + TRIAL_STEP_TICKS
FOLLOW_HOLD_SECONDS = 0.30
TRIAL_MAX_DRIFT_TICKS = math.floor(12 * TICKS_PER_DEGREE)
MAX_ARM_SECONDS = 15
HOME_TOLERANCE_TICKS = math.floor(2.5 * TICKS_PER_DEGREE)
HOME_TIME_FACTOR = 4
HOME_TIME_MARGIN = 10
MAX_FEEDBACK_GAP = 1.0
FEEDBACK_CONFIG = CONFIG.with_name("follower.feedback.local.json")
GRIPPER_HOME_CONFIG = CONFIG.with_name("gripper.home.local.json")


def inspect_registers(bus):
    registers = ("Present_Voltage", "Status", "Operating_Mode", "Torque_Enable",
                 "Goal_Position", "Present_Position")
    return {name: bus.sync_read(name, normalize=False) for name in registers}


def check_motion_state(bus, enabled, *, startup_stop=None, deadline=None):
    try:
        torque = bus.sync_read("Torque_Enable", normalize=False)
    except ConnectionError:
        # Only the viewer's first post-enable read may be retried, never a write.
        if (startup_stop is None or deadline is None or startup_stop.wait(0.005)
                or time.monotonic() >= deadline):
            raise
        torque = bus.sync_read("Torque_Enable", normalize=False)
    expected = {name: int(name in enabled) for name in bus.motors}
    if torque != expected:
        raise RuntimeError(f"Unexpected torque states: {torque}")
    status = bus.sync_read("Status", normalize=False)
    if set(status) != set(expected) or any(status.values()):
        raise RuntimeError(f"Motor fault or missing state: {status}")


def check_sample(bus, joint, active):
    check_motion_state(bus, {joint} if active else ())
    return bus.read("Present_Position", joint, normalize=False)


@contextmanager
def armed_joint(bus, joint, origin, stop, position_bounds=None):
    # Copy raw ticks directly between registers on the same motor.
    bus.write("Goal_Position", joint, origin, normalize=False)
    if bus.read("Goal_Position", joint, normalize=False) != origin:
        raise RuntimeError("Preloaded goal did not verify")
    actual = bus.read("Present_Position", joint, normalize=False)
    if abs(actual - origin) > 2:
        raise RuntimeError("Joint moved after preload. Support it before rearming.")
    if position_bounds is not None and not position_bounds[0] <= actual <= position_bounds[1]:
        raise RuntimeError("Joint moved outside calibration before torque enable")
    if stop.is_set():
        raise RuntimeError("Stopped before enabling torque")
    try:
        bus.write("Torque_Enable", joint, 1, normalize=False)
        yield
    finally:
        try:
            bus.write("Torque_Enable", joint, 0, normalize=False)
            if bus.read("Torque_Enable", joint, normalize=False) != 0:
                raise RuntimeError("Torque still enabled")
        except Exception as exc:
            raise RuntimeError("Torque-off unconfirmed. Cut motor power at the workbench.") from exc
        print(f"STOP: torque-off verified on motor {bus.motors[joint].id}", flush=True)


def follow_step(joint, gap):
    """Return the slew allowance in ticks per nominal 30 Hz interval."""
    maximum = 3 if joint == "gripper" else TRIAL_STEP_TICKS
    rate = 4 if gap <= 18 else 3 if gap <= 23 else 2 if gap <= 29 else 1
    return max(0, min(maximum, rate, FOLLOW_HOLD_TICKS - gap))


def half_rate_step(allowance, remainder):
    # Carry only half a tick, never a backlog. A hold discards the remainder.
    if not allowance:
        return 0, 0
    return divmod(allowance + remainder, 2)


class FollowGuard:
    """Pause the entire pose on lag. Never retry a write or re-enable torque."""

    def __init__(self):
        self.held_since = None

    def update(self, goals, positions, now):
        gaps = {j: abs(positions[j] - goals[j]) for j in goals}
        worst = max(gaps, key=gaps.get)
        gap = gaps[worst]
        timed_out = self.held_since is not None and now - self.held_since >= FOLLOW_HOLD_SECONDS
        if gap > FOLLOW_HARD_TICKS or (timed_out and gap > FOLLOW_RESUME_TICKS):
            cause = "hard limit" if gap > FOLLOW_HARD_TICKS else "hold timeout"
            raise RuntimeError(f"{worst}: feedback {cause}; actual={positions[worst]}, "
                               f"goal={goals[worst]}, gap={gap} ticks")
        if self.held_since is None and gap >= FOLLOW_HOLD_TICKS:
            self.held_since = now
            print(f"HOLD: {worst} gap={gap} actual={positions[worst]} goal={goals[worst]}; "
                  "all goals frozen, torque ON", flush=True)
        elif self.held_since is not None and gap <= FOLLOW_RESUME_TICKS:
            print(f"RESUME: max gap={gap} after {(now - self.held_since)*1000:.0f} ms", flush=True)
            self.held_since = None
        if self.held_since is not None:
            return dict.fromkeys(goals, 0)
        return {j: follow_step(j, gap) for j, gap in gaps.items()}


def next_goal(previous, origin, delta_deg, calibration, *, travel=TRIAL_TRAVEL_TICKS,
              step=TRIAL_STEP_TICKS, goal_bounds=None):
    offset = round(delta_deg * TICKS_PER_DEGREE)
    requested = origin + min(max(offset, -travel), travel)
    low, high = calibration.range_min, calibration.range_max
    if goal_bounds is not None:
        low, high = max(low, goal_bounds[0]), min(high, goal_bounds[1])
    bounded = min(max(requested, low), high)
    return previous + min(max(bounded - previous, -step), step)


def trial_limits(model, row, calibration):
    joint = row["actuator"]
    midpoint = (calibration.range_min + calibration.range_max) / 2
    gain = row["scale"] * row["direction"]
    sim_lo, sim_hi = model.actuator_ctrlrange[model.actuator(joint).id]
    sim_deg_lo, sim_deg_hi = sorted(math.degrees(value) * gain + row["offset_deg"]
                                   for value in (sim_lo, sim_hi))
    preview_lo, preview_hi = row["limits_deg"]
    lo = max(preview_lo + 3, sim_deg_lo + 3,
             (calibration.range_min + TRAVEL_TICKS - midpoint) / TICKS_PER_DEGREE)
    hi = min(preview_hi - 3, sim_deg_hi - 3,
             (calibration.range_max - TRAVEL_TICKS - midpoint) / TICKS_PER_DEGREE)
    if lo > hi:
        raise ValueError(f"{joint} has no starting position with travel in both directions")
    return midpoint, lo, hi


def home_targets(env, rows, bus):
    # The environment is freshly reset, before aligning to follower feedback.
    targets = convert_targets(env.model, env.data.ctrl, rows)
    homes = {}
    for target, row in zip(targets[:len(ARM_JOINTS)], rows):
        joint = target.actuator
        if joint != ARM_JOINTS[target.motor_id - 1]:
            raise ValueError(f"Unexpected arm joint for motor {target.motor_id}: {joint}")
        calibration = bus.calibration[joint]
        midpoint, lo, hi = trial_limits(env.model, row, calibration)
        goal = round(midpoint + target.mapped_deg * TICKS_PER_DEGREE)
        tolerance = HOME_TOLERANCE_TICKS / TICKS_PER_DEGREE
        angle = (goal - midpoint) / TICKS_PER_DEGREE
        if target.limited or not lo + tolerance <= angle <= hi - tolerance:
            raise ValueError(f"{joint}: MuJoCo default lacks clearance in the trial start range")
        homes[joint] = (goal, midpoint, lo, hi)
    return homes


def gripper_home(env, bus, feedback_config, capture=False):
    midpoint = (bus.calibration["gripper"].range_min + bus.calibration["gripper"].range_max) / 2
    cal = bus.calibration["gripper"]
    sim_deg = math.degrees(env.data.ctrl[env.model.actuator("gripper").id])
    port = json.loads(feedback_config.read_text(encoding="utf-8"))["follower_port"]
    reference = dict(port=port, sim_deg=sim_deg, motor_id=cal.id,
                     homing_offset=cal.homing_offset, range_min=cal.range_min, range_max=cal.range_max)
    if capture:
        position = check_sample(bus, "gripper", active=False)
        if not cal.range_min <= position <= cal.range_max:
            raise RuntimeError("Gripper is outside calibration")
        reference["position_ticks"] = position
        GRIPPER_HOME_CONFIG.write_text(json.dumps(reference, indent=2) + "\n", encoding="utf-8")
        print(f"Recorded gripper home: {position} ticks for MuJoCo {sim_deg:+.2f} deg")
        return
    if not GRIPPER_HOME_CONFIG.is_file():
        return None
    saved = json.loads(GRIPPER_HOME_CONFIG.read_text(encoding="utf-8"))
    if any(saved.get(key) != value for key, value in reference.items()):
        raise ValueError("Gripper home does not match the current simulation or follower calibration")
    goal = saved.get("position_ticks")
    if type(goal) is not int or not cal.range_min <= goal <= cal.range_max:
        raise ValueError("Recorded gripper home is outside calibration")
    return goal, midpoint, (cal.range_min - midpoint) / TICKS_PER_DEGREE, (cal.range_max - midpoint) / TICKS_PER_DEGREE


def report_home(bus, homes):
    read_angles(bus)
    actual = bus.sync_read("Present_Position", normalize=False)
    print(" ID  Joint             Actual      Home  Start range (gripper: calibration)")
    for joint, (goal, midpoint, lo, hi) in homes.items():
        angle = (actual[joint] - midpoint) / TICKS_PER_DEGREE
        home = (goal - midpoint) / TICKS_PER_DEGREE
        cal = bus.calibration[joint]
        if not cal.range_min <= actual[joint] <= cal.range_max:
            state = "OUTSIDE CALIBRATION"
        elif abs(actual[joint] - goal) <= HOME_TOLERANCE_TICKS:
            state = "AT HOME"
        else:
            state = "READY" if lo <= angle <= hi else "OUTSIDE TRIAL START RANGE"
        print(f"{bus.motors[joint].id:3d}  {joint:14s} {angle:+8.2f} {home:+9.2f}"
              f"  [{lo:+.1f}, {hi:+.1f}]  {state}")
    if "gripper" not in homes:
        print("  6  gripper                              HOME NOT RECORDED")


def read_pose(bus, enabled):
    check_motion_state(bus, enabled)
    positions = bus.sync_read("Present_Position", normalize=False)
    if set(positions) != set(bus.motors):
        raise RuntimeError(f"Incomplete position feedback: {positions}")
    return positions


def check_homing_path(bus, positions, goals, paths):
    for joint, goal in goals.items():
        actual = positions[joint]
        cal = bus.calibration[joint]
        lo, hi = paths[joint]
        if (not cal.range_min <= actual <= cal.range_max
                or not lo - HOME_TOLERANCE_TICKS <= actual <= hi + HOME_TOLERANCE_TICKS
                or abs(actual - goal) > MAX_DRIFT_TICKS):
            raise RuntimeError(f"{joint}: feedback left the homing path or lagged the target")


def verify_home_pose(bus, homes, enabled):
    positions = read_pose(bus, enabled)
    off_target = {}
    for joint, (goal, midpoint, lo, hi) in homes.items():
        angle = (positions[joint] - midpoint) / TICKS_PER_DEGREE
        if not lo <= angle <= hi or abs(positions[joint] - goal) > HOME_TOLERANCE_TICKS:
            off_target[joint] = round(angle, 2)
    return off_target


def move_all_home(bus, homes):
    initial = read_pose(bus, ())
    modes = bus.sync_read("Operating_Mode", normalize=False)
    blocked = []
    for joint in homes:
        cal = bus.calibration[joint]
        if not cal.range_min <= initial[joint] <= cal.range_max:
            blocked.append(f"{joint}: {initial[joint]} outside [{cal.range_min}, {cal.range_max}]")
        if modes.get(joint) != 0:
            blocked.append(f"{joint}: position mode is required")
    if "gripper" not in homes:
        blocked.append("gripper: record MuJoCo home before moving")
    if blocked:
        raise RuntimeError("HOME BLOCKED: " + " | ".join(blocked))

    if not verify_home_pose(bus, homes, ()):
        print("AT HOME: all six joints")
        return

    stop = Event()
    old_handlers = {sig: signal.signal(sig, lambda *_: stop.set())
                    for sig in (signal.SIGINT, signal.SIGTERM)}
    period = 1 / FEEDBACK_HZ
    goals = {}
    paths = {}
    try:
        with ExitStack() as cleanup:
            for joint, (target, _, _, _) in homes.items():
                positions = read_pose(bus, goals)
                check_homing_path(bus, positions, goals, paths)
                origin = positions[joint]
                cal = bus.calibration[joint]
                if not cal.range_min <= origin <= cal.range_max:
                    raise RuntimeError(f"{joint}: moved outside calibration during preload")
                cleanup.enter_context(armed_joint(bus, joint, origin, stop, (cal.range_min, cal.range_max)))
                goals[joint] = origin
                paths[joint] = sorted((origin, target))

            for joint, (target, _, _, _) in homes.items():
                print(f"HOME: {joint}, {goals[joint]} -> {target} ticks. Ctrl+C to stop.", flush=True)
                deadline = (time.monotonic()
                            + abs(target - goals[joint]) * period * HOME_TIME_FACTOR
                            + HOME_TIME_MARGIN)
                last_sample = time.monotonic()
                settled = 0
                last_progress = last_sample
                while not stop.wait(max(0, last_sample + period - time.monotonic())):
                    sample_start = time.monotonic()
                    positions = read_pose(bus, goals)
                    now = time.monotonic()
                    if stop.is_set():
                        break
                    if now >= deadline:
                        raise RuntimeError(
                            f"{joint}: homing time limit reached at "
                            f"{positions[joint]} ticks (target {target})"
                        )
                    if now - sample_start > MAX_FEEDBACK_GAP:
                        raise RuntimeError(f"{joint}: feedback read stalled for over {MAX_FEEDBACK_GAP:.1f}s")
                    last_sample = sample_start
                    check_homing_path(bus, positions, goals, paths)
                    if goals[joint] != target:
                        goals[joint] += 1 if goals[joint] < target else -1
                        bus.write("Goal_Position", joint, goals[joint], normalize=False)
                        if now - last_progress >= 1:
                            print(f"  progress: goal {goals[joint]} / {target}, "
                                  f"feedback {positions[joint]} ticks", flush=True)
                            last_progress = now
                    else:
                        settled = settled + 1 if abs(positions[joint] - target) <= HOME_TOLERANCE_TICKS else 0
                        if settled >= 5:
                            break
                if stop.is_set():
                    raise RuntimeError("Full-pose homing stopped")
            off_target = verify_home_pose(bus, homes, goals)
            if off_target:
                raise RuntimeError(f"Full pose did not settle at home: {off_target}")
            print("AT HOME WITH TORQUE: all six joints", flush=True)
        if stop.wait(0.25):
            raise RuntimeError("Full-pose homing stopped")
        off_target = verify_home_pose(bus, homes, ())
        if off_target:
            raise RuntimeError(f"Pose moved after torque off (degrees): {off_target}")
        print("AT HOME: all six joints, torque off verified", flush=True)
    finally:
        for sig, handler in old_handlers.items():
            signal.signal(sig, handler)


def move_home(bus, joint, home):
    target, midpoint, lo, hi = home
    cal = bus.calibration[joint]
    if bus.read("Operating_Mode", joint, normalize=False) != 0:
        raise RuntimeError(f"{joint} must already be in position mode")
    origin = check_sample(bus, joint, active=False)
    if not cal.range_min <= origin <= cal.range_max:
        raise RuntimeError(f"{joint}: starting position {origin} is outside calibration "
                           f"[{cal.range_min}, {cal.range_max}]")
    if abs(target - origin) <= HOME_TOLERANCE_TICKS:
        print(f"AT HOME: {joint}")
        return

    stop = Event()
    old_handlers = {sig: signal.signal(sig, lambda *_: stop.set())
                    for sig in (signal.SIGINT, signal.SIGTERM)}
    period = 1 / FEEDBACK_HZ
    goal = origin
    settled_samples = 0
    path_lo, path_hi = sorted((origin, target))
    try:
        print(f"HOME: {joint}, {origin} -> {target} ticks. Ctrl+C to stop.", flush=True)
        with armed_joint(bus, joint, origin, stop, (cal.range_min, cal.range_max)):
            deadline = time.monotonic() + abs(target - origin) * period + 4
            last_sample = time.monotonic()
            while not stop.wait(max(0, last_sample + period - time.monotonic())):
                sample_start = time.monotonic()
                actual = check_sample(bus, joint, active=True)
                now = time.monotonic()
                if stop.is_set():
                    break
                if now >= deadline or now - last_sample > 0.2:
                    raise RuntimeError(f"{joint}: homing timed out or feedback stalled")
                last_sample = sample_start
                if (not cal.range_min <= actual <= cal.range_max
                        or not path_lo - HOME_TOLERANCE_TICKS <= actual <= path_hi + HOME_TOLERANCE_TICKS
                        or abs(actual - goal) > MAX_DRIFT_TICKS):
                    raise RuntimeError(f"{joint}: feedback left the homing path or lagged the target")
                if goal != target:
                    goal += 1 if goal < target else -1
                    bus.write("Goal_Position", joint, goal, normalize=False)
                else:
                    settled_samples = settled_samples + 1 if abs(actual - target) <= HOME_TOLERANCE_TICKS else 0
                    if settled_samples >= 5:
                        break
            if stop.is_set():
                raise RuntimeError(f"{joint}: homing stopped")
        if stop.wait(0.25):
            raise RuntimeError(f"{joint}: homing stopped")
        actual = check_sample(bus, joint, active=False)
        angle = (actual - midpoint) / TICKS_PER_DEGREE
        if not lo <= angle <= hi or abs(actual - target) > HOME_TOLERANCE_TICKS:
            raise RuntimeError(f"{joint}: {angle:+.2f} deg after torque off; home position not held")
        print(f"AT HOME: {joint} {angle:+.2f} deg, within the trial start range", flush=True)
    finally:
        for sig, handler in old_handlers.items():
            signal.signal(sig, handler)


def trial_viewer(env, rows, bus, motor_id):
    import mujoco.viewer as viewer_api

    model, data = env.model, env.data
    joint = ARM_JOINTS[motor_id - 1]
    row = next(row for row in rows if row["actuator"] == joint)
    if row["motor_id"] != motor_id:
        raise ValueError(f"Expected {joint} to be motor {motor_id}")
    label = f"Motor {motor_id} ({joint})"
    if bus.read("Operating_Mode", joint, normalize=False) != 0:
        raise RuntimeError(f"{label} must already be in position mode")
    check_sample(bus, joint, active=False)
    align_virtual_pose(env, rows, read_angles(bus))
    actuator = model.actuator(joint).id
    joint_id = model.actuator_trnid[actuator, 0]
    calibration = bus.calibration[joint]
    midpoint = (calibration.range_min + calibration.range_max) / 2
    start_lo = (calibration.range_min - midpoint) / TICKS_PER_DEGREE
    start_hi = (calibration.range_max - midpoint) / TICKS_PER_DEGREE
    gain = row["scale"] * row["direction"]
    arm, return_to_origin, stop = Event(), Event(), Event()

    def key_callback(key):
        if key == ord("A"):
            arm.set()
        elif key == ord("R"):
            return_to_origin.set()
        elif key == ord("S"):
            stop.set()

    previous_term = signal.signal(signal.SIGTERM, lambda *_: stop.set())
    try:
        print(f"{label} only. Support the arm and keep the work area clear. "
              "Press A in MuJoCo to ARM, R to return to the trial start, or S to STOP.", flush=True)
        with viewer_api.launch_passive(model, data, key_callback=key_callback) as viewer, ExitStack() as cleanup:
            armed_at = None
            last_sample = next_display = 0.0
            last_readiness = None
            period = 1 / FEEDBACK_HZ
            while viewer.is_running() and not stop.is_set():
                start = time.monotonic()
                viewer.sync()
                active = armed_at is not None
                if active and (start - armed_at >= MAX_ARM_SECONDS or start - last_sample > 0.2):
                    break
                if start - last_sample >= period:
                    actual = check_sample(bus, joint, active)
                    last_sample = start
                    if active:
                        if abs(actual - origin) > TRIAL_MAX_DRIFT_TICKS:
                            raise RuntimeError(f"{label} feedback left the test envelope")
                        if not stop.is_set() and viewer.is_running():
                            if time.monotonic() - start > 0.2:
                                break
                            with viewer.lock():
                                if return_to_origin.is_set():
                                    return_to_origin.clear()
                                    data.ctrl[actuator] = reference
                                    print(f"RETURN: {label} target reset to the trial start", flush=True)
                                sim_delta_deg = math.degrees(data.ctrl[actuator] - reference) * gain
                            goal = next_goal(previous, origin, sim_delta_deg, calibration)
                            if goal != previous:
                                bus.write("Goal_Position", joint, goal, normalize=False)
                                previous = goal
                            if start >= next_display:
                                print(f"{label} goal {(goal - origin) / TICKS_PER_DEGREE:+.2f} deg "
                                      f"| feedback {(actual - origin) / TICKS_PER_DEGREE:+.2f} deg",
                                      flush=True)
                                next_display = start + 0.1
                    else:
                        angle = (actual - midpoint) / TICKS_PER_DEGREE
                        ready = calibration.range_min <= actual <= calibration.range_max
                        readiness = (ready, round(angle, 1))
                        if readiness != last_readiness and start >= next_display:
                            state = "READY" if ready else "ARM BLOCKED"
                            print(f"{state}: {label} {angle:+.1f} deg | "
                                  f"calibrated range [{start_lo:+.1f}, {start_hi:+.1f}] deg",
                                  flush=True)
                            last_readiness = readiness
                            next_display = start + 0.25
                        if arm.is_set() and not stop.is_set() and viewer.is_running():
                            arm.clear()
                            if ready:
                                return_to_origin.clear()
                                reference = math.radians((angle - row["offset_deg"]) / gain)
                                with viewer.lock():
                                    data.ctrl[actuator] = reference
                                    data.qpos[model.jnt_qposadr[joint_id]] = reference
                                    mujoco.mj_forward(model, data)
                                origin = previous = actual
                                cleanup.enter_context(armed_joint(bus, joint, origin, stop))
                                armed_at = time.monotonic()
                                last_sample = armed_at
                                print(f"ARMED: use {joint} slider. +/-10 deg, "
                                      "about 10 deg/s, 15 second window.", flush=True)
                            else:
                                print("ARM ignored. Adjust the supported joint, then press A again.", flush=True)
                with viewer.lock():
                    mujoco.mj_step(model, data)
                time.sleep(max(0.0, model.opt.timestep - (time.monotonic() - start)))
    finally:
        signal.signal(signal.SIGTERM, previous_term)


class ArmBlocked(RuntimeError):
    """A read-only check rejected ARM before any torque write."""


def startup_bounds(joint, cal):
    # All axes use their calibrated bounds; the jaw has no special startup band.
    return cal.range_min, cal.range_max


def check_stored_goals(bus, joints, origins, tolerance=ARM_GOAL_TOLERANCE_TICKS):
    goals = bus.sync_read("Goal_Position", normalize=False)
    positions = read_pose(bus, ())
    for joint in joints:
        low, high = startup_bounds(joint, bus.calibration[joint])
        goal = goals.get(joint)
        actual = positions[joint]
        if (goal is None or not low <= goal <= high
                or not low <= actual <= high
                or abs(actual - origins[joint]) > ARM_POSE_STABILITY_TICKS
                or abs(goal - actual) > tolerance
                or abs(goal - origins[joint]) > tolerance):
            raise ArmBlocked(
                f"motor {bus.motors[joint].id} ({joint}): stored goal={goal}, "
                f"feedback={actual}, reference={origins[joint]} ticks. No torque enabled."
            )
    return {joint: goals[joint] for joint in joints}


def release_joints(bus, joints):
    failures = []
    for joint in reversed(joints):
        try:
            bus.write("Torque_Enable", joint, 0, normalize=False)
            if bus.read("Torque_Enable", joint, normalize=False) != 0:
                failures.append(joint)
            else:
                print(f"STOP: torque-off verified on motor {bus.motors[joint].id}", flush=True)
        except Exception:
            failures.append(joint)
    if failures:
        raise RuntimeError(f"Torque-off unconfirmed on {failures}. Cut motor power at the workbench.")
    check_motion_state(bus, set())


class PreloadStopped(RuntimeError):
    """A preload failed, but the subsequent six-axis torque-off check passed."""


def preload_plan(bus, stored, actual, bounds):
    if set(stored) != set(ALL_JOINTS):
        raise ArmBlocked("Incomplete goal feedback; no preload attempted")
    updates = {}
    for joint in ALL_JOINTS:
        lo, hi = startup_bounds(joint, bus.calibration[joint])
        if bounds is not None:
            low, high = bounds[joint][1]
            lo, hi = max(lo, low + 1), min(hi, high - 1)
        if not lo <= actual[joint] <= hi:
            raise ArmBlocked(f"{joint}: outside preload limits")
        if not lo <= stored[joint] <= hi or abs(stored[joint] - actual[joint]) > ARM_POSE_STABILITY_TICKS:
            updates[joint] = actual[joint]
    return updates


def verify_quiet_off(bus, cancelled):
    # A sync read at +1 ms missed a torque transition on this follower.
    # Cross-check individual registers as well as a delayed full-bus read.
    start = time.monotonic()
    samples = []
    for delay in (0.0, 0.005, 0.025):
        time.sleep(max(0.0, start + delay - time.monotonic()))
        check_motion_state(bus, set())
        for joint in ALL_JOINTS:
            if bus.read("Torque_Enable", joint, normalize=False) != 0:
                raise RuntimeError(f"motor {bus.motors[joint].id}: unexpected torque after OFF")
        samples.append(round((time.monotonic() - start) * 1000, 2))
        if cancelled() or time.monotonic() - start > 0.10:
            raise RuntimeError("Preload cancelled or OFF verification delayed")
    return samples


def abort_preload(bus):
    try:
        release_joints(bus, ALL_JOINTS)
        verify_quiet_off(bus, lambda: False)
    except Exception as exc:
        raise RuntimeError("Torque-off unconfirmed. Cut motor power at the workbench NOW.") from exc


def preload_current(bus, current, cancelled, bounds=None, confirmed=None):
    start = time.monotonic()
    stored = bus.sync_read("Goal_Position", normalize=False)
    actual = read_pose(bus, ())
    updates = preload_plan(bus, stored, actual, bounds)
    if any(abs(actual[j] - current[j]) > ARM_POSE_STABILITY_TICKS for j in ALL_JOINTS):
        raise ArmBlocked("Pose changed before preload")
    if confirmed is not None and set(updates) != confirmed:
        raise ArmBlocked("Preload plan changed. Press P to review again.")
    if cancelled() or time.monotonic() - start > 0.02:
        raise ArmBlocked("Preload cancelled or stale position sample")
    if not updates:
        print("PRELOAD skipped: all six goals match; no goal write.", flush=True)
        return actual, stored
    expected = {**stored, **updates}
    off = dict.fromkeys(ALL_JOINTS, 0)
    try:
        # A goal write can power a joint. Send OFF even on a lost packet/interrupt.
        # Do not put reads, logging or sleeps between these two commands.
        try:
            bus.sync_write("Goal_Position", updates, normalize=False, num_retry=0)
        finally:
            bus.sync_write("Torque_Enable", off, normalize=False, num_retry=0)
        samples = verify_quiet_off(bus, cancelled)
        if bus.sync_read("Goal_Position", normalize=False) != expected:
            raise RuntimeError("Preload readback mismatch")
        after = read_pose(bus, ())
        if (cancelled() or time.monotonic() - start > 0.10
                or any(abs(after[j] - actual[j]) > ARM_POSE_STABILITY_TICKS for j in ALL_JOINTS)):
            raise RuntimeError("Preload interrupted, delayed, or arm moved")
    except BaseException as exc:
        abort_preload(bus)
        if isinstance(exc, Exception):
            raise PreloadStopped(str(exc)) from exc
        raise
    print(f"PRELOAD ONLY: updated={updates} OFF verified at ms={samples} goals={expected} actual={after}",
          flush=True)
    # Never transition from a goal write to explicit torque-on on the same keypress.
    return None


@contextmanager
def armed_joints(bus, joints, origins, stop, *, viewer_start=False, expected_goals=None,
                 tolerance=ARM_GOAL_TOLERANCE_TICKS):
    # On this STS bus a goal write can enable torque. Only reuse verified goals.
    goals = check_stored_goals(bus, joints, origins, tolerance)
    if expected_goals is not None and goals != expected_goals:
        raise ArmBlocked("Stored goals changed after alignment. Restart to recompute travel limits.")
    if stop.is_set():
        raise ArmBlocked("stopped before enabling torque")
    try:
        deadline = time.monotonic() + 0.12
        for joint in joints:
            if stop.is_set() or time.monotonic() >= deadline:
                raise RuntimeError("Stopped during torque enable")
            bus.write("Torque_Enable", joint, 1, normalize=False)
        if viewer_start and (stop.wait(0.005) or time.monotonic() >= deadline):
            raise RuntimeError("Stopped before torque verification")
        check_motion_state(bus, set(joints), startup_stop=stop if viewer_start else None, deadline=deadline)
        if stop.is_set() or time.monotonic() >= deadline:
            raise RuntimeError("Torque verification stopped or exceeded 120 ms")
        yield goals
    finally:
        release_joints(bus, joints)


def verify_wrist_pair(bus, rows, joints=WRIST_PAIR):
    if bus.port != "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B91044481-if00":
        raise RuntimeError("Unexpected follower port")
    if [bus.motors[j].id for j in (*ARM_JOINTS, "gripper")] != list(range(1, 7)):
        raise RuntimeError("Unexpected joint IDs")
    for register, expected in (("Model_Number", 777), ("Firmware_Major_Version", 3),
                               ("Firmware_Minor_Version", 10)):
        values = bus.sync_read(register, normalize=False)
        if any(values.get(j) != expected for j in joints):
            raise RuntimeError(f"Unexpected {register}: {values}")
    cal = bus.calibration["gripper"]
    if ((cal.range_min, cal.range_max, cal.homing_offset) != (1553, 2994, -1593)
            or bus.read("Torque_Limit", "gripper", normalize=False) != 500):
        raise RuntimeError("Gripper calibration or torque limit changed")
    wrist, jaw = rows[4:6]
    if (wrist["direction"], wrist["scale"], wrist["offset_deg"]) != (1, 0.889, 0):
        raise RuntimeError("Unexpected wrist mapping")
    midpoint = (cal.range_min + cal.range_max) / 2
    for (angle, degree), target, tick in zip(jaw["points_deg"], (0, 50, 100), (1566, 1962, 2725)):
        if angle != target or round(midpoint + degree * TICKS_PER_DEGREE) != tick:
            raise RuntimeError("Unexpected gripper mapping")


def bounded_slider(joint, value, limits):
    lo, hi = limits
    if lo <= value <= hi:
        return value
    # MuJoCo 3.3.5 builds Control sliders with "%.4g" endpoints.
    edge = lo if value < lo else hi
    if math.isclose(value, float(format(edge, ".4g")), rel_tol=0, abs_tol=1e-6):
        return edge
    raise RuntimeError(f"{joint}: unexpected slider value {value:.9g} rad; "
                       f"expected [{lo:.9g}, {hi:.9g}] rad")


def relative_target(joint, value, center, limits):
    """The viewer slider stays centered even when the real travel is asymmetric."""
    if not -1.0 <= value <= 1.0:
        raise RuntimeError(f"{joint}: invalid relative slider {value}")
    low, high = limits
    if not low <= center <= high:
        raise RuntimeError(f"{joint}: neutral pose outside trial range")
    edge = low if value < 0 else high
    # Interpolation can land one floating-point unit outside an endpoint.
    return min(high, max(low, center + abs(value) * (edge - center)))


def extended_slider_range(row, cal, origin, model_limits):
    import numpy as np

    joint = row["actuator"]
    midpoint = (cal.range_min + cal.range_max) / 2
    travel = EXTENDED_TRAVEL_TICKS + ARM_POSE_STABILITY_TICKS
    endpoints = (origin - travel, origin + travel)
    if not all(cal.range_min <= p <= cal.range_max for p in endpoints):
        raise ArmBlocked(f"{joint}: insufficient calibrated travel for +/-15 deg")
    angles = [(p - midpoint) / TICKS_PER_DEGREE for p in endpoints]
    lo, hi = row["limits_deg"]
    if not lo <= angles[0] < angles[1] <= hi:
        raise ArmBlocked(f"{joint}: +/-15 deg would exceed mapped limits")
    if joint == "gripper":
        sim, motor = zip(*sorted(row["points_deg"], key=lambda point: point[1]))
        if not motor[0] <= angles[0] < angles[1] <= motor[-1]:
            raise ArmBlocked("6: not enough mapped gripper travel")
        controls = np.interp(angles, motor, sim)
    else:
        gain = row["scale"] * row["direction"]
        controls = [(angle - row["offset_deg"]) / gain for angle in angles]
    low, high = sorted(map(math.radians, controls))
    if not model_limits[0] <= low < high <= model_limits[1]:
        raise ArmBlocked(f"{joint}: +/-15 deg would exceed MuJoCo limits")
    return low, high


def wide_trial_limits(row, cal, origin, goal, model_limits, travel=WIDE_TRAVEL_TICKS):
    import numpy as np

    joint = row["actuator"]
    midpoint = (cal.range_min + cal.range_max) / 2
    sim_lo, sim_hi = map(math.degrees, model_limits)
    lo, hi = row["limits_deg"]
    if joint == "gripper":
        sim, motor = map(np.asarray, zip(*row["points_deg"]))
        mapped_limits = np.interp((sim_lo, sim_hi), sim, motor)
        if motor[0] > motor[-1]:
            sim, motor = sim[::-1], motor[::-1]

        def inverse(angles):
            return np.interp(angles, motor, sim)
    else:
        gain, offset = row["scale"] * row["direction"], row["offset_deg"]
        mapped_limits = (sim_lo * gain + offset, sim_hi * gain + offset)

        def inverse(angles):
            return [(angle - offset) / gain for angle in angles]

    # Leave one full tracking-error allowance before the mapped or calibrated limits.
    low = max(cal.range_min, math.ceil(midpoint + max(lo, min(mapped_limits)) * TICKS_PER_DEGREE))
    high = min(cal.range_max, math.floor(midpoint + min(hi, max(mapped_limits)) * TICKS_PER_DEGREE))
    low += FOLLOW_HARD_TICKS
    high -= FOLLOW_HARD_TICKS
    if not low < origin < high:
        raise ArmBlocked(f"{joint}: {origin} ticks | start {low + 1}..{high - 1}")
    low = max(low, origin - travel)
    high = min(high, origin + travel)
    if not low < min(origin, goal) <= max(origin, goal) < high:
        raise ArmBlocked(f"{joint}: starting pose or goal too close to the travel limits")
    # The neutral slider maps to the existing goal, not to a fresh goal write.
    angles = [(target - goal + origin - midpoint) / TICKS_PER_DEGREE for target in (low, high)]
    slider_lo, slider_hi = sorted(map(math.radians, inverse(angles)))
    controls = max(slider_lo, model_limits[0]), min(slider_hi, model_limits[1])
    if not controls[0] < controls[1]:
        raise ArmBlocked(f"{joint}: no valid slider range for this starting pose")
    return controls, (low, high)


def mirror_pose(env, rows, bus, positions, travel, goals=None):
    angles = {}
    limits = {}
    for row in rows:
        joint = row["actuator"]
        cal = bus.calibration[joint]
        center = (cal.range_min + cal.range_max) / 2
        angles[joint] = (positions[joint] - center) / TICKS_PER_DEGREE
    env.data.qvel[:] = 0
    boundary = align_virtual_pose(env, rows, angles)
    # Report the usable start interval even when the preview had to clamp a joint.
    for row in rows:
        joint = row["actuator"]
        cal = bus.calibration[joint]
        pos = positions[joint]
        actuator = env.model.actuator(joint).id
        goal = pos if goals is None else goals[joint]
        limits[joint] = wide_trial_limits(row, cal, pos, goal, env.model.actuator_ctrlrange[actuator], travel)
    if boundary:
        raise ArmBlocked("CLAMPED: " + ", ".join(boundary))
    return limits


def global_trial_viewer(env, rows, bus, *, wrist_pair=False, six_axis=False, extended=False,
                        wide=False, wide_degrees=0,
                        from_current=False, hold_motor_3=False, only_motor_3=False,
                        gamepad=None):
    import mujoco.viewer as viewer_api

    model, data = env.model, env.data
    if wrist_pair and six_axis:
        raise ValueError("Select exactly one trial mode")
    if from_current and not six_axis:
        raise ValueError("Live start requires all six motors")
    if hold_motor_3 and only_motor_3:
        raise ValueError("Select only one motor 3 comparison mode")
    if (hold_motor_3 or only_motor_3) and not from_current:
        raise ValueError("Motor 3 comparisons require a live start")
    peak_gaps = {}
    if wide and not wide_degrees:
        wide_degrees = 30
    wide = bool(wide_degrees)
    if wide_degrees not in (0, 30, 60) or (wide_degrees == 60 and not from_current):
        raise ValueError("60-degree trials require a live start")
    if ((extended or wide) and not six_axis) or (extended and wide):
        raise ValueError("Select one six-axis range")
    if gamepad is not None and (not from_current or extended or wide or hold_motor_3 or only_motor_3):
        raise ValueError("Gamepad live control requires the six-axis live start")
    degrees = wide_degrees if wide else 15 if extended else 5
    guarded_travel = math.floor(degrees * TICKS_PER_DEGREE)
    title = f"SIX AXES +/-{degrees} deg" if six_axis else "ROUND 3"
    joints = ALL_JOINTS if six_axis else WRIST_PAIR if wrist_pair else ARM_JOINTS
    gamepad_mapper = None
    gamepad_ids = [model.actuator(joint).id for joint in joints] if gamepad is not None else []
    if gamepad is not None:
        title += " | GAMEPAD"
    held_joints = set()
    if hold_motor_3 or only_motor_3:
        if bus.motors["elbow_flex"].id != 3:
            raise ValueError("Expected elbow_flex on motor 3")
        held_joints = set(joints) - {"elbow_flex"} if only_motor_3 else {"elbow_flex"}
        title += " | ONLY 3" if only_motor_3 else " | 3 FIXED"
        print(f"{title}: preload may power motors. Once armed, fixed motors hold their verified goals. "
              "Feedback and stops remain active.", flush=True)
    with_jaw = "gripper" in joints
    if with_jaw:
        verify_wrist_pair(bus, rows, joints)
    row_by_joint = {row["actuator"]: row for row in rows}
    if not set(joints) <= set(row_by_joint):
        raise ValueError("Mapping is missing one or more arm joints")
    modes = bus.sync_read("Operating_Mode", normalize=False)
    if any(modes.get(joint) != 0 for joint in joints):
        raise RuntimeError("Selected motors must already be in position mode")
    initial = read_pose(bus, ())
    origins = {joint: initial[joint] for joint in joints}
    calibrations = {joint: bus.calibration[joint] for joint in joints}
    if gamepad is not None:
        guarded_travel = max(cal.range_max - cal.range_min for cal in calibrations.values())
        title = "SIX AXES | FULL MAPPED RANGE | GAMEPAD"
    wide_goals = check_stored_goals(bus, joints, origins) if wide and not from_current else None
    goal_bounds = {}
    references, actuators, gains = {}, {}, {}
    align_virtual_pose(env, rows, read_angles(bus))
    for joint in joints:
        cal = calibrations[joint]
        if not from_current and not cal.range_min <= origins[joint] <= cal.range_max:
            raise RuntimeError(f"{joint}: current position is outside calibration")
        row = row_by_joint[joint]
        if from_current:
            actuators[joint] = model.actuator(joint).id
            references[joint] = float(data.ctrl[actuators[joint]])
            if joint != "gripper":
                gains[joint] = row["scale"] * row["direction"]
            continue
        if joint == "gripper":
            actuator = model.actuator(joint).id
            actuators[joint] = actuator
            references[joint] = float(data.ctrl[actuator])
            continue
        gain = row["scale"] * row["direction"]
        degrees = (origins[joint] - (cal.range_min + cal.range_max) / 2) / TICKS_PER_DEGREE
        sim_reference = math.radians((degrees - row["offset_deg"]) / gain)
        actuator = model.actuator(joint).id
        ctrl_lo, ctrl_hi = model.actuator_ctrlrange[actuator]
        if not ctrl_lo <= sim_reference <= ctrl_hi:
            raise RuntimeError(f"{joint}: mapped starting pose is outside the MuJoCo actuator range")
        references[joint] = sim_reference
        actuators[joint] = actuator
        gains[joint] = gain

    if with_jaw and not from_current:
        jaw_reference = convert_targets(model, data.ctrl, rows)[5].mapped_deg
        # Restrict the viewer sliders too, so the small test range is easy to select.
        for joint in joints:
            span = 3.5 if joint == "gripper" else 5.0 if six_axis else 10.0
            actuator = actuators[joint]
            lo, hi = model.actuator_ctrlrange[actuator]
            center = references[joint]
            if wide:
                slider, goal_bounds[joint] = wide_trial_limits(
                    row_by_joint[joint], calibrations[joint], origins[joint], wide_goals[joint], (lo, hi),
                    travel=guarded_travel
                )
                if not slider[0] < center < slider[1]:
                    raise ArmBlocked(f"{joint}: starting slider outside the wide trial range")
                model.actuator_ctrlrange[actuator] = slider
                low, high = ((limit - origins[joint]) / TICKS_PER_DEGREE for limit in goal_bounds[joint])
                print(f"TRAVEL id={bus.motors[joint].id} {joint}: {low:+.1f} to {high:+.1f} motor deg", flush=True)
                continue
            if extended:
                model.actuator_ctrlrange[actuator] = extended_slider_range(
                    row_by_joint[joint], calibrations[joint], origins[joint], (lo, hi)
                )
                continue
            model.actuator_ctrlrange[actuator] = (max(lo, center - math.radians(span)),
                                                  min(hi, center + math.radians(span)))
    # Keep the measured follower pose as the slider reference after alignment.
    for joint in joints:
        data.ctrl[actuators[joint]] = references[joint]
        joint_id = model.actuator_trnid[actuators[joint], 0]
        data.qpos[model.jnt_qposadr[joint_id]] = references[joint]
    mujoco.mj_forward(model, data)
    if from_current:
        print("LIVE MIRROR: P checks the pose. A within 5 s performs ONLY the displayed action. "
              "PRELOAD can power motors. S cancels.", flush=True)
    if six_axis:
        print(f"FOLLOW: all six axes HOLD >= {FOLLOW_HOLD_TICKS}, RESUME <= {FOLLOW_RESUME_TICKS}, "
              f"STOP > {FOLLOW_HARD_TICKS} ticks or HOLD timeout {FOLLOW_HOLD_SECONDS:.2f}s", flush=True)
    if not from_current:
        try:
            check_stored_goals(bus, joints, origins)
        except ArmBlocked as exc:
            if with_jaw:
                raise
            print(f"ARM BLOCKED: {exc}", flush=True)
        else:
            print("READY: stored goals match the follower; torque is OFF on all six. "
                  "MuJoCo is aligned to the follower. Press A in the viewer to arm.", flush=True)

    arm, return_to_origin, stop = Event(), Event(), Event()
    prepare = Event()
    stable_since = confirm_until = 0.0
    confirmed_updates = None
    prepared = False

    def key_callback(key):
        if from_current and key == ord("P"):
            prepare.set()
        elif key == ord("A"):
            arm.set()
        elif key == ord("R"):
            return_to_origin.set()
        elif key == ord("S"):
            stop.set()

    old_handlers = {sig: signal.signal(sig, lambda *_: stop.set())
                    for sig in (signal.SIGINT, signal.SIGTERM)}
    armed_at = None
    ticks = {}
    try:
        label = ("ROUND 3: motors 5 and 6 only. Motors 1-4 are OFF. Empty the jaw."
                 if wrist_pair else "GLOBAL TRIAL: motors 1-5 only; gripper motor 6 remains torque-off.")
        if six_axis:
            label = f"{title}: motors 1-6. Empty the jaw. Keep hands away."
        if gamepad is not None:
            label += " GAMEPAD CONTROL; viewer sliders are ignored."
        arm_keys = "P to review, then A" if from_current else "A"
        print(label + f" Support the arm and clear the work area. Press {arm_keys} to ARM, "
              "R to return all sliders to this pose, or S to STOP.", flush=True)
        # The passive viewer can retain its launch-time slider ranges. Keep its
        # relative controls separate from the absolute angles used by mj_step.
        view_model, view_data = model, data
        if from_current:
            view_model = copy.copy(model)
            view_model.actuator_ctrlrange[:] = (-1.0, 1.0)
            view_data = mujoco.MjData(view_model)
            view_data.qpos[:] = data.qpos
            mujoco.mj_forward(view_model, view_data)
            if gamepad is None:
                print("CONTROL: relative sliders [-1, 1]; 0 = captured pose", flush=True)
        with viewer_api.launch_passive(view_model, view_data, key_callback=key_callback) as viewer, ExitStack() as cleanup:
            def trial_status(state):
                if with_jaw:
                    viewer.set_texts((mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                                      f"{title}   |   {state}\n" + joint_labels, ""))

            joint_labels = "\n".join(f"{bus.motors[j].id} {j}" + (" [FIXED]" if j in held_joints else "")
                                     for j in joints)
            trial_status("LIVE MIRROR - TORQUE OFF" if from_current else "READY - TORQUE OFF")
            mirror_state = None
            preload_locked = False
            last_sample = next_display = 0.0
            period = 1 / (SIX_AXIS_HZ if six_axis else FEEDBACK_HZ)
            next_sample = next_physics = 0.0
            active_joints = set(joints)
            guard = FollowGuard() if six_axis else None
            remainders = dict.fromkeys(joints, 0)
            steps = {j: JAW_STEP_TICKS if j == "gripper" else TRIAL_STEP_TICKS for j in joints}
            live_state = "ARMED - LIVE"
            while viewer.is_running() and not stop.is_set():
                start = time.monotonic()
                if from_current:
                    with viewer.lock():
                        view_data.qpos[:] = data.qpos
                        view_data.qvel[:] = data.qvel
                        view_data.time = data.time
                        if armed_at is None or gamepad is not None:
                            view_data.ctrl[:] = 0
                        mujoco.mj_forward(view_model, view_data)
                viewer.sync()
                active = armed_at is not None
                if stop.is_set() or not viewer.is_running():
                    break
                if active and time.monotonic() - last_sample > 0.2:
                    raise RuntimeError("Global trial stopped: feedback loop stalled for over 200 ms")
                sample_due = start >= next_sample if six_axis else start - last_sample >= period
                if sample_due:
                    # Skip missed deadlines instead of sending a burst of commands.
                    if six_axis:
                        next_sample = (next_sample + period if start - next_sample < period / 4
                                       else start + period)
                    try:
                        positions = read_pose(bus, active_joints if active else ())
                    except Exception as exc:
                        if active or not from_current or not prepared or preload_locked:
                            raise
                        abort_preload(bus)
                        preload_locked = True
                        arm.clear()
                        prepare.clear()
                        confirm_until = 0.0
                        print(f"PRELOAD FAULT: late feedback error: {exc}. Verified all six OFF.", flush=True)
                        continue
                    snapshot = gamepad.poll(time.monotonic()) if gamepad is not None else None
                    if gamepad is not None and active and not valid_axes(snapshot):
                        print("GAMEPAD STOP: input lost; releasing torque, no automatic restart.", flush=True)
                        break
                    if from_current and not active:
                        moving = (not stable_since or start - last_sample > 0.1
                                  or any(abs(positions[j] - origins[j]) > ARM_POSE_STABILITY_TICKS for j in joints))
                        if moving:
                            origins = positions.copy()
                            stable_since = start
                            confirm_until = 0.0
                        ready = False
                        try:
                            with viewer.lock():
                                mirror_limits = mirror_pose(env, rows, bus, positions, guarded_travel)
                        except ArmBlocked as exc:
                            state = f"BLOCKED: {exc}"
                            stable_since = confirm_until = 0.0
                        else:
                            ready = start - stable_since >= 0.4
                            state = "READY - P to review" if ready else "WAIT - keep still"
                            if ready and gamepad is not None and not is_neutral(snapshot):
                                ready = False
                                confirm_until = 0.0
                                state = "WAIT GAMEPAD NEUTRAL" if valid_axes(snapshot) else "WAIT GAMEPAD"
                        if preload_locked:
                            ready = False
                            confirm_until = 0.0
                            state = "PRELOAD FAULT - READ ONLY | S to exit"
                        if prepare.is_set():
                            prepare.clear()
                            arm.clear()
                            if ready:
                                confirm_until = 0.0
                                try:
                                    stored = bus.sync_read("Goal_Position", normalize=False)
                                    confirmed_updates = set(preload_plan(bus, stored, positions, mirror_limits))
                                except ArmBlocked as exc:
                                    state = f"BLOCKED: {exc}"
                                else:
                                    print(f"REVIEW: actual={positions} stored={stored}", flush=True)
                                    confirm_until = start + 5.0
                        if start < confirm_until:
                            ids = ",".join(str(bus.motors[j].id) for j in joints if j in confirmed_updates)
                            state = f"A = PRELOAD ONLY [{ids}] - MAY POWER" if ids else "A = ARM"
                        else:
                            arm.clear()
                        if state != mirror_state or start >= next_display:
                            if state != mirror_state:
                                print(f"MIRROR: {state} | torque OFF | {positions}", flush=True)
                            mirror_state = state
                            values = ["Present (ticks)"] + [str(positions[j]) for j in joints]
                            viewer.set_texts((mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                                              f"{title} | OFF | {state}\n{joint_labels}" if gamepad is not None
                                              else f"LIVE MIRROR | OFF | {state}\n{joint_labels}", "\n".join(values)))
                            next_display = start + 0.1
                    last_sample = start
                    if active:
                        if held_joints or gamepad is not None:
                            for j in joints:
                                gap = abs(positions[j] - previous[j])
                                if j not in peak_gaps or gap > peak_gaps[j][0]:
                                    peak_gaps[j] = gap, start - armed_at, previous[j], positions[j]
                        if with_jaw:
                            for j in joints:
                                lo, hi, _ = ticks[j]
                                ticks[j] = min(lo, positions[j]), max(hi, positions[j]), positions[j]
                        if wrist_pair:
                            for j in ARM_JOINTS[:4]:
                                if abs(positions[j] - initial[j]) > MAX_DRIFT_TICKS:
                                    raise RuntimeError(f"Unpowered motor {bus.motors[j].id} shifted "
                                                       f"{initial[j]} -> {positions[j]} ticks; check arm support")
                        for joint in joints:
                            actual, origin = positions[joint], origins[joint]
                            cal = calibrations[joint]
                            max_drift = TRIAL_MAX_DRIFT_TICKS
                            if six_axis or joint == "gripper":
                                max_drift = guarded_travel + ARM_GOAL_TOLERANCE_TICKS
                                if not six_axis and abs(actual - previous[joint]) > TRAVEL_TICKS:
                                    raise RuntimeError(f"{joint}: feedback outside trial limits: "
                                                       f"actual={actual}, goal={previous[joint]}, start={origin}")
                            if (not cal.range_min <= actual <= cal.range_max
                                    or abs(actual - origin) > max_drift):
                                raise RuntimeError(
                                    f"Motor {bus.motors[joint].id} ({joint}): feedback left the test envelope; "
                                    f"position={actual}, origin={origin}, sent_goal={previous[joint]}, "
                                    f"calibration=[{cal.range_min}, {cal.range_max}] ticks"
                                )
                        if guard is not None:
                            allowances = guard.update(previous, positions, time.monotonic())
                            for j, allowance in allowances.items():
                                steps[j], remainders[j] = half_rate_step(allowance, remainders[j])
                            state = "HOLD - TORQUE ON" if guard.held_since is not None else "ARMED - LIVE"
                            if state != live_state:
                                live_state = state
                                next_display = 0.0
                        with viewer.lock():
                            if return_to_origin.is_set():
                                return_to_origin.clear()
                                if from_current:
                                    view_data.ctrl[:] = 0
                                for joint in joints:
                                    data.ctrl[actuators[joint]] = references[joint]
                                if gamepad_mapper is not None:
                                    gamepad_mapper.reset(data.ctrl[gamepad_ids])
                                print("RETURN: all targets reset to the trial start", flush=True)
                            if gamepad_mapper is not None:
                                if guard.held_since is None:
                                    data.ctrl[gamepad_ids] = gamepad_mapper.update(snapshot, period)
                            elif from_current:
                                for held_joint in held_joints:
                                    view_data.ctrl[actuators[held_joint]] = 0
                                for joint, actuator in actuators.items():
                                    data.ctrl[actuator] = relative_target(
                                        joint, view_data.ctrl[actuator], references[joint],
                                        model.actuator_ctrlrange[actuator]
                                    )
                            elif with_jaw:
                                for joint, actuator in actuators.items():
                                    data.ctrl[actuator] = bounded_slider(
                                        joint, data.ctrl[actuator], model.actuator_ctrlrange[actuator]
                                    )
                            deltas = {
                                joint: math.degrees(data.ctrl[actuators[joint]] - references[joint]) * gains[joint]
                                for joint in gains
                            }
                            if with_jaw:
                                jaw = convert_targets(model, data.ctrl, rows)[5]
                                if jaw.limited:
                                    raise RuntimeError("Gripper slider left the measured mapping")
                                deltas["gripper"] = jaw.mapped_deg - jaw_reference
                        for joint in joints:
                            if joint in held_joints:
                                steps[joint] = 0
                                continue
                            if stop.is_set() or not viewer.is_running():
                                break
                            if time.monotonic() - start > 0.2:
                                raise RuntimeError("Global trial stopped: feedback sample took over 200 ms")
                            # A neutral slider keeps the verified stored goal, not a new position write.
                            goal_offset = (stored_goals[joint] - origins[joint]) / TICKS_PER_DEGREE
                            goal = next_goal(
                                previous[joint], origins[joint], deltas[joint] + goal_offset, calibrations[joint],
                                travel=guarded_travel if six_axis or joint == "gripper" else TRIAL_TRAVEL_TICKS,
                                step=steps[joint],
                                goal_bounds=goal_bounds.get(joint),
                            )
                            if goal != previous[joint]:
                                bus.write("Goal_Position", joint, goal, normalize=False)
                                previous[joint] = goal
                        if start >= next_display:
                            if with_jaw:
                                source = "Pad" if gamepad is not None else "Slider"
                                lines = [f"{source}  |  Goal  |  Actual (deg)  |  Ticks  |  Step"]
                                for j in joints:
                                    goal_deg = (previous[j] - origins[j]) / TICKS_PER_DEGREE
                                    actual_deg = (positions[j] - origins[j]) / TICKS_PER_DEGREE
                                    lines.append(f"{deltas[j]:+.1f}    |    {goal_deg:+.1f}    |    {actual_deg:+.1f}    |    {positions[j]}   |   {steps[j]}")
                                    print(f"TICKS +{start - armed_at:.2f}s id={bus.motors[j].id} "
                                          f"goal={previous[j]} actual={positions[j]} step={steps[j]}", flush=True)
                                viewer.set_texts((mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                                                  f"{live_state} | {title}\n" + joint_labels, "\n".join(lines)))
                            goals_text = ", ".join(
                                f"{bus.motors[j].id}:{(previous[j] - origins[j]) / TICKS_PER_DEGREE:+.1f}"
                                for j in joints
                            )
                            feedback = ", ".join(
                                f"{bus.motors[j].id}:{(positions[j] - origins[j]) / TICKS_PER_DEGREE:+.1f}"
                                for j in joints
                            )
                            print(f"GLOBAL +{start - armed_at:.1f}s | GOAL deg: {goals_text} "
                                  f"| FEEDBACK deg: {feedback}", flush=True)
                            next_display = start + (0.25 if with_jaw else 1)
                    elif arm.is_set() and not stop.is_set() and viewer.is_running():
                        arm.clear()
                        if from_current:
                            if time.monotonic() >= confirm_until:
                                continue
                            confirm_until = 0.0
                        if any(abs(positions[j] - origins[j]) > ARM_POSE_STABILITY_TICKS for j in joints):
                            trial_status("BLOCKED - RESTART")
                            print("ARM BLOCKED: pose changed since alignment; restart to realign.", flush=True)
                            continue
                        if with_jaw:
                            verify_wrist_pair(bus, rows, joints)
                            modes = bus.sync_read("Operating_Mode", normalize=False)
                            if any(modes.get(j) != 0 for j in joints):
                                raise ArmBlocked("Position mode changed; inspect motors")
                        if wrist_pair:
                            if any(abs(positions[j] - initial[j]) > MAX_DRIFT_TICKS for j in ARM_JOINTS[:4]):
                                raise ArmBlocked("Support moved; realign before enabling")
                        current = {joint: positions[joint] for joint in joints}
                        return_to_origin.clear()
                        if gamepad is not None and not is_neutral(gamepad.poll(time.monotonic())):
                            print("ARM BLOCKED: gamepad must be connected and neutral.", flush=True)
                            continue
                        if from_current:
                            if stop.is_set() or not viewer.is_running():
                                break
                            try:
                                result = preload_current(
                                    bus, current, lambda: stop.is_set() or not viewer.is_running(),
                                    bounds=mirror_limits, confirmed=confirmed_updates
                                )
                                if result is None:
                                    stable_since = 0.0
                                    prepared = True
                                    prepare.clear()
                                    arm.clear()
                                    trial_status("PRELOADED - TORQUE OFF")
                                    print("PRELOADED: torque OFF. Wait for READY, then press P again.", flush=True)
                                    continue
                                current, wide_goals = result
                                with viewer.lock():
                                    mirror_limits = mirror_pose(env, rows, bus, current, guarded_travel, wide_goals)
                                    jaw_reference = convert_targets(model, data.ctrl, rows)[5].mapped_deg
                                    view_data.ctrl[:] = 0
                                    for j, actuator in actuators.items():
                                        references[j] = float(data.ctrl[actuator])
                                        slider, goal_bounds[j] = mirror_limits[j]
                                        model.actuator_ctrlrange[actuator] = slider
                            except PreloadStopped as exc:
                                preload_locked = True
                                print(f"PRELOAD FAULT: {exc}. Verified all six OFF. Read-only until exit.", flush=True)
                                continue
                            except ArmBlocked as exc:
                                print(f"ARM BLOCKED: {exc}", flush=True)
                                stable_since = 0.0
                                continue
                        with viewer.lock():
                            for joint in joints:
                                data.ctrl[actuators[joint]] = references[joint]
                            if gamepad is not None:
                                gamepad_mapper = GamepadMapper(
                                    data.ctrl[gamepad_ids], model.actuator_ctrlrange[gamepad_ids],
                                    speed=GAMEPAD_LIVE_SPEED,
                                )
                        if stop.is_set() or not viewer.is_running():
                            break
                        if gamepad is not None and not is_neutral(gamepad.poll(time.monotonic())):
                            print("ARM BLOCKED: gamepad changed after review.", flush=True)
                            continue
                        trace = ()
                        try:
                            with trace_arm_start(bus, joints) as trace:
                                stored_goals = cleanup.enter_context(
                                    armed_joints(bus, joints, current, stop, viewer_start=True,
                                                 expected_goals=wide_goals,
                                                 tolerance=ARM_POSE_STABILITY_TICKS if from_current
                                                 else ARM_GOAL_TOLERANCE_TICKS)
                                )
                            previous = stored_goals.copy()
                            origins = current
                            if with_jaw:
                                ticks = {j: (origins[j],) * 3 for j in joints}
                                print(f"TICKS START: {origins}", flush=True)
                            last_sample = armed_at = time.monotonic()
                            next_sample = last_sample + period
                        except ArmBlocked as exc:
                            trial_status("BLOCKED - TORQUE OFF")
                            print(f"ARM BLOCKED: {exc}", flush=True)
                            if from_current:
                                break
                            continue
                        finally:
                            print_arm_trace(trace)
                        trial_status("ARMED - LIVE")
                        limits = ("5 wrist +/-10 deg; 6 jaw +/-5 motor deg maximum."
                                  if wrist_pair else "+/-10 deg per axis, about 10 deg/s.")
                        if six_axis:
                            limits = (f"{title} maximum; {SIX_AXIS_HZ} Hz target, arms up to 2 ticks/update, "
                                      "jaw 1-2. HOLD keeps torque ON.")
                        print(f"ARMED: {limits} Press R to return or S to stop.", flush=True)
                if six_axis:
                    now = time.monotonic()
                    if now >= next_physics:
                        next_physics = now + model.opt.timestep
                        if not from_current or armed_at is not None:
                            with viewer.lock():
                                mujoco.mj_step(model, data)
                    wake_at = min(next_physics, next_sample)
                else:
                    with viewer.lock():
                        mujoco.mj_step(model, data)
                    wake_at = start + model.opt.timestep
                time.sleep(max(0.0, wake_at - time.monotonic()))
        if armed_at is not None:
            print("END: all six motors torque off verified. Restart the command for another round.", flush=True)
            if with_jaw:
                time.sleep(0.25)
                released = read_pose(bus, ())
                print("TICKS AFTER OFF +250ms:", {j: released[j] for j in joints}, flush=True)
    finally:
        for sig, handler in old_handlers.items():
            signal.signal(sig, handler)
        for j, (lo, hi, last) in ticks.items():
            print(f"TICKS SUMMARY id={bus.motors[j].id} start={origins[j]} min={lo} max={hi} "
                  f"span={hi - lo} last_active={last}", flush=True)
        for j, (gap, elapsed, goal, actual) in peak_gaps.items():
            print(f"PEAK GAP id={bus.motors[j].id} ticks={gap} at=+{elapsed:.3f}s "
                  f"goal={goal} actual={actual}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--feedback-config", type=Path, default=FEEDBACK_CONFIG)
    parser.add_argument("--from-current", action="store_true",
                        help="Six axes: mirror actual positions, P then A to preload and arm locally")
    comparison = parser.add_mutually_exclusive_group()
    comparison.add_argument("--hold-motor-3", action="store_true",
                            help="Live start: hold motor 3 at the verified goal while armed; ignore its slider")
    comparison.add_argument("--only-motor-3", action="store_true",
                            help="Live start: only motor 3 accepts slider input; all six motors powered when armed")
    parser.add_argument("--gamepad", action="store_true",
                        help="Use DualSense targets across the mapped six-axis live range")
    parser.add_argument("--motor-id", type=int, choices=range(1, 6),
                        help="Select one arm joint (trial default: motor 1)")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--inspect", action="store_true", help="Read registers without setting goals or torque")
    mode.add_argument("--trial", action="store_true", help="Open the single-joint trial and wait for ARM")
    mode.add_argument("--global-trial", action="store_true",
                      help="Follow the five arm sliders together; keep gripper torque-off")
    mode.add_argument("--wrist-gripper-trial", action="store_true",
                      help="Round 3: only motors 5 and 6; requires a supported arm and preloaded jaw")
    mode.add_argument("--six-axis-trial", action="store_true",
                      help="Six axes with empty gripper: +/-5 deg sliders or mapped range with --gamepad")
    mode.add_argument("--six-axis-15", action="store_true",
                      help="Second empty six-axis trial: +/-15 motor deg with unchanged slew limits")
    mode.add_argument("--six-axis-30", action="store_true",
                      help="Third empty six-axis trial: up to +/-30 motor deg with per-axis limits")
    mode.add_argument("--six-axis-60", action="store_true",
                      help="Live-start six-axis trial: up to +/-60 motor deg with per-axis limits")
    mode.add_argument("--home-check", action="store_true", help="Compare the follower with MuJoCo defaults without motion")
    mode.add_argument("--home", action="store_true", help="Move the selected arm joint to the MuJoCo default")
    mode.add_argument("--home-all", action="store_true", help="Move all six joints to the MuJoCo default")
    mode.add_argument("--capture-gripper-home", action="store_true",
                      help="Record the current gripper position as the MuJoCo default without motion")
    args = parser.parse_args()
    if args.home and args.motor_id is None:
        parser.error("--home requires --motor-id")
    if args.global_trial and args.motor_id is not None:
        parser.error("--global-trial cannot be combined with --motor-id")
    if args.wrist_gripper_trial and args.motor_id is not None:
        parser.error("--wrist-gripper-trial cannot be combined with --motor-id")
    wide_degrees = 60 if args.six_axis_60 else 30 if args.six_axis_30 else 0
    six_axis = args.six_axis_trial or args.six_axis_15 or bool(wide_degrees)
    if args.six_axis_60 and not args.from_current:
        parser.error("--six-axis-60 requires --from-current")
    if args.from_current and not six_axis:
        parser.error("--from-current requires a six-axis trial")
    if (args.hold_motor_3 or args.only_motor_3) and not args.from_current:
        parser.error("Motor 3 comparisons require --from-current")
    if args.gamepad and (not args.from_current or not args.six_axis_trial
                         or args.hold_motor_3 or args.only_motor_3):
        parser.error("--gamepad requires --six-axis-trial --from-current")
    if six_axis and args.motor_id is not None:
        parser.error("Six-axis trials cannot be combined with --motor-id")
    env = SO101PickPlaceEnv()
    try:
        with_jaw = args.wrist_gripper_trial or six_axis
        mapping = CONFIG.with_name("gripper.preview.local.json") if with_jaw else CONFIG
        rows = load_mapping(env.model, mapping)
        with ExitStack() as cleanup:
            gamepad = LinuxJoystick() if args.gamepad else None
            if gamepad is not None:
                cleanup.callback(gamepad.close)
            bus = cleanup.enter_context(open_feedback(args.feedback_config, rows))
            if args.inspect:
                report = inspect_registers(bus)
                report["Present_Voltage"] = {name: value / 10 for name, value in report["Present_Voltage"].items()}
                print(json.dumps(report, indent=2))
            elif args.trial:
                trial_viewer(env, rows, bus, args.motor_id or 1)
            elif args.global_trial or with_jaw:
                global_trial_viewer(env, rows, bus, wrist_pair=args.wrist_gripper_trial,
                                    six_axis=six_axis, extended=args.six_axis_15, wide_degrees=wide_degrees,
                                    from_current=args.from_current, hold_motor_3=args.hold_motor_3,
                                    only_motor_3=args.only_motor_3, gamepad=gamepad)
            elif args.capture_gripper_home:
                gripper_home(env, bus, args.feedback_config, capture=True)
            else:
                homes = home_targets(env, rows, bus)
                if args.home:
                    joint = ARM_JOINTS[args.motor_id - 1]
                    move_home(bus, joint, homes[joint])
                else:
                    gripper = gripper_home(env, bus, args.feedback_config)
                    if gripper is not None:
                        homes["gripper"] = gripper
                    if args.home_all:
                        move_all_home(bus, homes)
                    else:
                        report_home(bus, homes)
    finally:
        env.close()


if __name__ == "__main__":
    main()
