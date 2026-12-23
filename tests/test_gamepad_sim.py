import contextlib
import io
import unittest
from unittest.mock import patch

import mujoco
import numpy as np

from inputs import gamepad
from so101_pick_place_env import SO101PickPlaceEnv


NEUTRAL = dict.fromkeys(gamepad.REQUIRED_AXES, 0.0) | {gamepad.Z: -1.0}
DT = 0.01


class GamepadTest(unittest.TestCase):
    def setUp(self):
        self.env = SO101PickPlaceEnv()
        self.addCleanup(self.env.close)
        self.ids = self.env.actuator_ids
        self.limits = self.env.model.actuator_ctrlrange[self.ids]
        self.start = self.env.data.ctrl[self.ids]
        self.mapper = gamepad.GamepadMapper(self.start, self.limits)
        self.mapper.update(NEUTRAL, DT)

    def test_axes_independently_drive_the_expected_joint(self):
        for index, axis in enumerate((gamepad.RX, gamepad.RY, gamepad.HAT_Y, gamepad.Y, gamepad.X)):
            for sign in (-1, 1):
                with self.subTest(axis=axis, sign=sign):
                    self.mapper.reset(self.start)
                    self.mapper.update(NEUTRAL, DT)
                    actual = self.mapper.update(NEUTRAL | {axis: sign}, DT)
                    expected = self.start.copy()
                    expected[index] += sign * 0.9 * DT
                    np.testing.assert_allclose(actual, expected)

    def test_deadzone_and_held_input(self):
        np.testing.assert_array_equal(self.mapper.update(NEUTRAL | {gamepad.RX: 0.08}, DT), self.start)
        for _ in range(80):
            self.mapper.update(NEUTRAL | {gamepad.RX: 0.5}, DT)
        self.assertGreater(self.mapper.targets[0], self.start[0] + 0.2)
        before = self.mapper.targets.copy()
        np.testing.assert_array_equal(self.mapper.update(NEUTRAL, DT), before)

    def test_gripper_is_absolute_and_slew_limited(self):
        np.testing.assert_array_equal(self.mapper.update(NEUTRAL, DT), self.start)
        pressed = NEUTRAL | {gamepad.Z: 1.0}
        self.assertAlmostEqual(self.mapper.update(pressed, DT)[5], self.start[5] + 0.009)
        for _ in range(300):
            self.mapper.update(pressed, DT)
        self.assertAlmostEqual(self.mapper.targets[5], self.limits[5, 1])
        for _ in range(300):
            self.mapper.update(NEUTRAL, DT)
        self.assertAlmostEqual(self.mapper.targets[5], self.limits[5, 0])
        np.testing.assert_array_equal(self.mapper.targets[:5], self.start[:5])

    def test_reconnect_requires_neutral_and_long_stall_holds(self):
        pressed = NEUTRAL | {gamepad.RX: 1.0, gamepad.Z: 1.0}
        held = self.mapper.update(pressed, DT).copy()
        for axes, dt in ((None, DT), (pressed, DT), (NEUTRAL, DT), (pressed, 0.3)):
            np.testing.assert_array_equal(self.mapper.update(axes, dt), held)
        self.mapper.update(NEUTRAL, DT)
        self.assertGreater(self.mapper.update(pressed, DT)[0], held[0])

    def test_model_respects_limits_and_moves(self):
        for _ in range(500):
            self.env.data.ctrl[self.ids] = self.mapper.update(NEUTRAL | {gamepad.RX: 1.0}, DT)
            mujoco.mj_step(self.env.model, self.env.data)
        self.assertAlmostEqual(self.mapper.targets[0], self.limits[0, 1])
        self.assertGreater(self.env.data.qpos[self.env.qpos_ids[0]], self.start[0] + 0.1)

    def test_reader_uses_axis_codes_and_clears_latched_inputs(self):
        reader = gamepad.LinuxJoystick()
        reader.fd = 42
        reader.axis_codes = tuple(sorted(gamepad.REQUIRED_AXES, reverse=True))
        events = [gamepad.EVENT.pack(0, -32768 if code == gamepad.Z else 0, 0x82, index)
                  for index, code in enumerate(reader.axis_codes)]
        events.append(gamepad.EVENT.pack(1, 32767, 2, reader.axis_codes.index(gamepad.RX)))
        with patch.object(gamepad.os, "read", side_effect=[*events, BlockingIOError(), BlockingIOError(), b""]), \
                patch.object(gamepad.os, "close") as close, contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(reader.poll(1), NEUTRAL | {gamepad.RX: 1.0})
            self.assertEqual(reader.poll(2), NEUTRAL | {gamepad.RX: 1.0})
            self.assertIsNone(reader.poll(3))
            self.assertEqual(reader.axes, {})
            close.assert_called_once_with(42)

    def test_generic_dualsense_trigger_is_not_a_held_stick(self):
        reader = gamepad.LinuxJoystick()
        reader.fd = 42
        reader.layout = gamepad.GENERIC_DUALSENSE_LAYOUT
        reader.axes = {0: 0.0, 1: 0.0, 2: 0.0, 3: -1.0, 4: -1.0,
                       5: 0.0, 16: 0.0, 17: 0.0}
        with patch.object(gamepad.os, "read", side_effect=BlockingIOError()):
            self.assertEqual(reader.poll(1), NEUTRAL)
            reader.axes[gamepad.Z] = 0.5
            snapshot = reader.poll(2)
        self.assertEqual(snapshot, NEUTRAL | {gamepad.RX: 0.5})
        moved = self.mapper.update(snapshot, DT)
        self.assertGreater(moved[0], self.start[0])
        np.testing.assert_array_equal(moved[1:], self.start[1:])
