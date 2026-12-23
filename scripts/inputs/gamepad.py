"""Linux joystick sampling and normalized six-joint target generation."""

import fcntl
import math
import os
from pathlib import Path
import struct

import numpy as np

X, Y, Z, RX, RY, RZ, HAT_Y = 0, 1, 2, 3, 4, 5, 17
STICK_AXES = (RX, RY, Y, X)
REQUIRED_AXES = set(STICK_AXES) | {Z, HAT_Y}
STANDARD_LAYOUT = {axis: axis for axis in REQUIRED_AXES}
GENERIC_DUALSENSE_LAYOUT = STANDARD_LAYOUT | {RX: Z, RY: RZ, Z: RX}
EVENT = struct.Struct("=IhBB")
GET_AXIS_COUNT = 0x80016A11
GET_AXIS_MAP = 0x80406A32
INPUT_TIMEOUT = 0.25
TRIGGER_DEADZONE = 0.05
STICK_DEADZONE = 0.10


def deadzone(value, threshold):
    return math.copysign(max(0.0, (abs(value) - threshold) / (1 - threshold)), value)


def valid_axes(axes):
    return (axes is not None and REQUIRED_AXES <= axes.keys()
            and all(-1 <= axes[axis] <= 1 for axis in REQUIRED_AXES))


def is_neutral(axes, stick_deadzone=STICK_DEADZONE):
    return (valid_axes(axes) and all(abs(axes[axis]) <= stick_deadzone for axis in STICK_AXES)
            and abs(axes[HAT_Y]) <= 0.5 and (axes[Z] + 1) / 2 <= TRIGGER_DEADZONE)


class LinuxJoystick:
    def __init__(self, device=None):
        self.device = device
        self.path = None
        self.fd = None
        self.axis_codes = ()
        self.layout = STANDARD_LAYOUT
        self.axes = {}
        self.buttons = {}
        self.retry_at = 0.0
        self.status = "WAITING FOR DUALSENSE"

    def find_device(self):
        if self.device is not None:
            return self.device
        paths = []
        for entry in Path("/sys/class/input").glob("js*"):
            try:
                vendor = (entry / "device/id/vendor").read_text().strip()
                product = (entry / "device/id/product").read_text().strip()
            except OSError:
                continue
            if vendor == "054c" and product in {"0ce6", "0df2"}:
                paths.append(Path("/dev/input") / entry.name)
        if len(paths) > 1:
            raise OSError("Multiple DualSense controllers; choose one with --device.")
        return paths[0] if paths else None

    def connect(self):
        path = self.find_device()
        if path is None:
            return
        self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
        count = bytearray(1)
        mapping = bytearray(64)
        fcntl.ioctl(self.fd, GET_AXIS_COUNT, count)
        fcntl.ioctl(self.fd, GET_AXIS_MAP, mapping)
        self.axis_codes = tuple(mapping[:count[0]])
        self.path = path
        sys_device = Path("/sys/class/input") / path.resolve().name / "device"
        try:
            driver = (sys_device / "device/driver").resolve(strict=True).name
            vendor = (sys_device / "id/vendor").read_text().strip()
            product = (sys_device / "id/product").read_text().strip()
        except OSError:
            driver = vendor = product = ""
        generic = driver == "hid-generic" and vendor == "054c" and product in {"0ce6", "0df2"}
        self.layout = GENERIC_DUALSENSE_LAYOUT if generic else STANDARD_LAYOUT
        missing = set(self.layout.values()) - set(self.axis_codes)
        self.status = (f"{path}: missing axis codes {sorted(missing)}" if missing
                       else f"{path}: connected")
        print(f"GAMEPAD {self.status} | {driver or 'unknown driver'} | "
              f"axis codes by index: {self.axis_codes} | L2={self.layout[Z]}, "
              f"RSX={self.layout[RX]}, RSY={self.layout[RY]}", flush=True)

    def poll(self, now):
        try:
            if self.fd is None:
                if now < self.retry_at:
                    return None
                self.retry_at = now + 1
                self.connect()
                if self.fd is None:
                    return None
            for _ in range(256):
                try:
                    packet = os.read(self.fd, EVENT.size)
                except BlockingIOError:
                    return ({axis: self.axes[code] for axis, code in self.layout.items()}
                            if set(self.axes) >= set(self.layout.values()) else None)
                if len(packet) != EVENT.size:
                    raise OSError("Joystick disconnected or short input event")
                _, value, kind, index = EVENT.unpack(packet)
                kind &= 0x7F
                if kind == 2 and index < len(self.axis_codes):
                    self.axes[self.axis_codes[index]] = max(-1.0, value / 32767)
                elif kind == 1:
                    self.buttons[index] = bool(value)
            raise OSError("Joystick event backlog")
        except OSError as exc:
            self.close()
            self.retry_at = now + 1
            status = str(exc)
            if status != self.status:
                self.status = status
                print(f"GAMEPAD {status}; holding simulation targets", flush=True)
            return None

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
        self.fd = self.path = None
        self.axis_codes = ()
        self.layout = STANDARD_LAYOUT
        self.axes.clear()
        self.buttons.clear()


class GamepadMapper:
    """Map one input snapshot to six bounded absolute MuJoCo position targets."""

    def __init__(self, targets, limits, speed=0.9, stick_deadzone=STICK_DEADZONE):
        self.limits = np.asarray(limits)
        self.speed = speed
        self.stick_deadzone = stick_deadzone
        self.reset(targets)

    def reset(self, targets):
        self.targets = np.clip(np.asarray(targets, dtype=float), self.limits[:, 0], self.limits[:, 1])
        self.wait_for_neutral = True
        self.trigger_used = False

    def update(self, axes, elapsed):
        if not valid_axes(axes) or not 0 <= elapsed < INPUT_TIMEOUT:
            self.wait_for_neutral = True
            self.trigger_used = False
            return self.targets
        if self.wait_for_neutral:
            self.wait_for_neutral = not is_neutral(axes, self.stick_deadzone)
            return self.targets
        sticks = [deadzone(axes[axis], self.stick_deadzone) for axis in STICK_AXES]
        elbow = -1 if axes[HAT_Y] < -0.5 else int(axes[HAT_Y] > 0.5)
        trigger = deadzone((axes[Z] + 1) / 2, TRIGGER_DEADZONE)
        step = min(elapsed, 0.025) * self.speed
        self.targets[:5] += step * np.asarray((sticks[0], sticks[1], elbow, sticks[2], sticks[3]))
        self.trigger_used |= trigger > 0
        if self.trigger_used:
            lo, hi = self.limits[5]
            self.targets[5] += np.clip(lo + trigger * (hi - lo) - self.targets[5], -step, step)
        np.clip(self.targets, self.limits[:, 0], self.limits[:, 1], out=self.targets)
        return self.targets
