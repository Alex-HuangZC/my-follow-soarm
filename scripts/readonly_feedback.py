"""Read calibrated SO101 joint angles with torque disabled."""

from contextlib import contextmanager
import json
import math
from pathlib import Path
import shutil
import subprocess
import time

import numpy as np

FEEDBACK_HZ = 30


@contextmanager
def open_feedback(config_path, rows):
    from lerobot.motors import Motor, MotorCalibration, MotorNormMode
    from lerobot.motors.feetech import FeetechMotorsBus

    config = json.loads(config_path.read_text(encoding="utf-8"))
    port = Path(config["follower_port"])
    if port.parent != Path("/dev/serial/by-id") or not port.is_symlink() or not port.is_char_device():
        raise ValueError(f"Expected an available follower /dev/serial/by-id device: {port}")
    fuser = shutil.which("fuser")
    if fuser and subprocess.run([fuser, "-s", str(port)], check=False).returncode == 0:
        raise RuntimeError(f"Serial device in use: {port}")

    calibration_path = Path(config["calibration_file"]).expanduser()
    if not calibration_path.is_absolute():
        calibration_path = config_path.parent / calibration_path
    entries = json.loads(calibration_path.read_text(encoding="utf-8"))
    expected_ids = {row["actuator"]: row["motor_id"] for row in rows}
    if {name: entry["id"] for name, entry in entries.items()} != expected_ids:
        raise ValueError("Calibration joint names or motor IDs do not match the mapping")
    calibration = {name: MotorCalibration(**entry) for name, entry in entries.items()}
    motors = {
        name: Motor(motor_id, "sts3215", MotorNormMode.DEGREES)
        for name, motor_id in expected_ids.items()
    }
    bus = FeetechMotorsBus(str(port), motors, calibration)
    try:
        bus.connect(handshake=False)
        bus.set_baudrate(1_000_000)
        bus.port_handler.ser.write_timeout = 0.1
        read_angles(bus)
        if not bus.is_calibrated:
            raise RuntimeError("Follower calibration differs from the on-device registers")
        yield bus
    finally:
        if bus.is_connected:
            bus.disconnect(disable_torque=False)


def read_angles(bus):
    torque = bus.sync_read("Torque_Enable", normalize=False)
    if set(torque) != set(bus.motors) or any(value != 0 for value in torque.values()):
        raise RuntimeError(f"Expected all torque registers to be 0, got {torque}")
    angles = bus.sync_read("Present_Position")
    if set(angles) != set(bus.motors) or not all(map(math.isfinite, angles.values())):
        raise RuntimeError("Incomplete or invalid position feedback")
    return angles


def verify_rate(bus, seconds):
    count = round(seconds * FEEDBACK_HZ)
    period = 1 / FEEDBACK_HZ
    start = time.monotonic()
    timestamps, read_times = [], []
    for index in range(count):
        deadline = start + index * period
        time.sleep(max(0.0, deadline - time.monotonic()))
        timestamp = time.monotonic()
        angles = read_angles(bus)
        timestamps.append(timestamp)
        read_times.append(time.monotonic() - timestamp)
    jitter = np.abs(np.diff(timestamps) - period)
    report = {
        "frames": count,
        "torque": 0,
        "read_p95_ms": round(1000 * float(np.percentile(read_times, 95)), 3),
        "jitter_p95_ms": round(1000 * float(np.percentile(jitter, 95)), 3),
        "last_feedback_deg": {name: round(value, 3) for name, value in angles.items()},
    }
    print(json.dumps(report, indent=2))
