"""Use the Thor simulation model and a fake bus; never open a serial port."""

import contextlib
import io
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import mujoco.viewer

import single_joint_trial as trial
from inputs.gamepad import REQUIRED_AXES, RX, X, Z
from manual_reset_guide import print_stored_goal_screen

MIRROR_ELBOW_TICKS = 2866
NEUTRAL_PAD = dict.fromkeys(REQUIRED_AXES, 0.0) | {Z: -1.0}


class PairBus:
    port = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B91044481-if00"

    def __init__(self):
        names = (*trial.ARM_JOINTS, "gripper")
        self.motors = {name: SimpleNamespace(id=i) for i, name in enumerate(names, 1)}
        self.calibration = dict.fromkeys(names, SimpleNamespace(range_min=0, range_max=4095))
        self.calibration["gripper"] = SimpleNamespace(range_min=1553, range_max=2994, homing_offset=-1593)
        self.packet_handler = SimpleNamespace(readRx=None)
        self.positions = dict.fromkeys(names, 2048)
        self.positions["gripper"] = 2011
        self.goals = self.positions.copy()
        self.torque = dict.fromkeys(names, 0)
        self.writes = []
        self.allowed = trial.WRIST_PAIR

    def sync_read(self, reg, normalize=True):
        values = {"Torque_Enable": self.torque, "Goal_Position": self.goals, "Present_Position": self.positions}
        if reg in values:
            if normalize:
                return {j: (p - (self.calibration[j].range_min + self.calibration[j].range_max) / 2)
                        / trial.TICKS_PER_DEGREE for j, p in values[reg].items()}
            return values[reg].copy()
        return dict.fromkeys(self.motors, {"Model_Number": 777, "Firmware_Major_Version": 3,
                                          "Firmware_Minor_Version": 10, "Operating_Mode": 0, "Status": 0}[reg])

    def read(self, reg, joint, normalize):
        return 500 if reg == "Torque_Limit" else self.sync_read(reg, normalize)[joint]

    def write(self, reg, joint, value, normalize):
        assert joint in self.allowed and not normalize
        if reg == "Torque_Enable":
            self.torque[joint] = value
        else:
            assert reg == "Goal_Position" and self.torque[joint] == 1
            self.goals[joint] = self.positions[joint] = value
        self.writes.append((reg, joint, value))

    def sync_write(self, reg, values, normalize, num_retry):
        if reg == "Torque_Enable":
            assert not normalize and num_retry == 0 and values == dict.fromkeys(trial.ALL_JOINTS, 0)
            self.writes.append(("ALL_OFF", None, 0))
            self.torque.update(values)
            return
        assert reg == "Goal_Position" and not normalize and num_retry == 0
        assert not any(self.torque.values()) and values
        assert all(self.positions[j] == value for j, value in values.items())
        self.goals.update(values)
        self.writes.append(("PRELOAD", None, values.copy()))


class FollowGuardTest(unittest.TestCase):
    def test_60hz_slew_preserves_average_speed(self):
        for allowance in range(1, 5):
            remainder = total = 0
            for _ in range(60):
                step, remainder = trial.half_rate_step(allowance, remainder)
                self.assertLessEqual(step, 2)
                total += step
            self.assertEqual(total, allowance * 30)
        self.assertEqual(trial.half_rate_step(0, 1), (0, 0))

    def test_slew_tapers_before_hold(self):
        steps = [trial.follow_step("elbow_flex", gap) for gap in range(trial.FOLLOW_HOLD_TICKS + 1)]
        self.assertEqual(steps, sorted(steps, reverse=True))
        self.assertEqual([steps[i] for i in (0, 20, 27, 32, 50, 51)], [4, 3, 2, 1, 1, 0])
        self.assertTrue(all(gap + step <= trial.FOLLOW_HOLD_TICKS for gap, step in enumerate(steps)))
        self.assertEqual(trial.follow_step("gripper", 0), 3)

    def test_motor_3_transient_freezes_all_then_recovers(self):
        guard = trial.FollowGuard()
        goals = dict.fromkeys(trial.ALL_JOINTS, 2014)
        goals["elbow_flex"] = 2423
        positions = goals.copy()
        with contextlib.redirect_stdout(io.StringIO()) as log:
            for now, actual in ((0, 2475), (0.04, 2473), (0.08, 2470)):
                positions["elbow_flex"] = actual
                self.assertFalse(any(guard.update(goals, positions, now).values()))
            positions["elbow_flex"] = 2468
            steps = guard.update(goals, positions, 0.12)
        self.assertEqual(steps["elbow_flex"], 1)
        self.assertEqual(steps["wrist_roll"], 4)
        self.assertIn("RESUME:", log.getvalue())

    def test_hold_timeout_not_reset_by_noise(self):
        guard = trial.FollowGuard()
        with contextlib.redirect_stdout(io.StringIO()):
            for now, actual in ((0, 2475), (0.1, 2473), (0.2, 2475)):
                self.assertEqual(guard.update({"joint": 2423}, {"joint": actual}, now)["joint"], 0)
            with self.assertRaisesRegex(RuntimeError, "hold timeout"):
                guard.update({"joint": 2423}, {"joint": 2474}, 0.31)

    def test_hard_error_without_delay(self):
        with self.assertRaisesRegex(RuntimeError, "hard limit"):
            trial.FollowGuard().update({"joint": 2423}, {"joint": 2480}, 0)

    def test_expanded_follow_band_applies_to_all_six_axes(self):
        goals = dict.fromkeys(trial.ALL_JOINTS, 2048)
        for joint in goals:
            with self.subTest(joint=joint), contextlib.redirect_stdout(io.StringIO()):
                guard = trial.FollowGuard()
                positions = {**goals, joint: goals[joint] - 50}
                self.assertEqual(guard.update(goals, positions, 0)[joint], 1)
                positions[joint] -= 1
                self.assertFalse(any(guard.update(goals, positions, 0.05).values()))
                positions[joint] += 6
                self.assertEqual(guard.update(goals, positions, 0.10)[joint], 1)


class PairTest(unittest.TestCase):
    def setUp(self):
        self.bus = PairBus()
        self.env = trial.SO101PickPlaceEnv()
        self.addCleanup(self.env.close)
        self.rows = trial.load_mapping(self.env.model, trial.CONFIG.with_name("gripper.preview.local.json"))

    def test_guide_matches_preload_check(self):
        for actual, goal, ready in ((2016, 2012, True), (2011, 2028, True),
                                    (2011, 1994, True), (2011, 2029, False),
                                    (1850, 1849, True), (2101, 2100, True),
                                    (1552, 1553, False), (2995, 2994, False)):
            with self.subTest(actual=actual, goal=goal), contextlib.redirect_stdout(io.StringIO()):
                self.bus.positions["gripper"] = actual
                self.bus.goals["gripper"] = goal
                self.assertEqual(print_stored_goal_screen(self.bus, wrist_pair=True), ready)
                if ready:
                    trial.check_stored_goals(self.bus, trial.WRIST_PAIR, self.bus.positions)
                else:
                    with self.assertRaises(trial.ArmBlocked):
                        trial.check_stored_goals(self.bus, trial.WRIST_PAIR, self.bus.positions)
        self.assertEqual(self.bus.writes, [])

    def test_moving_jaw_still_blocked(self):
        reference = self.bus.positions.copy()
        self.bus.positions["gripper"] += 3
        with self.assertRaises(trial.ArmBlocked):
            trial.check_stored_goals(self.bus, trial.WRIST_PAIR, reference)
        self.assertEqual(self.bus.writes, [])

    def test_mirror_follows_moved_pose_without_writes(self):
        self.run_mirror([(101, "A"), (101.1, "P"), (101.3, "S")])
        self.assertEqual(self.bus.writes, [])

    def test_motion_cancels_confirmation(self):
        self.run_mirror([(101, "P"), (101.3, "A"), (102, "S")], move_again=True)
        self.assertEqual(self.bus.writes, [])

    def test_preload_only_never_auto_arms(self):
        statuses = self.run_mirror([(101, "P"), (101.3, "A"), (102, "A"), (102.5, "S")])
        self.assertTrue(any("PRELOAD ONLY [3]" in s[2] for s in statuses))
        self.assertTrue(any("PRELOADED" in s[2] for s in statuses))
        self.assertEqual(self.bus.writes, [("PRELOAD", None, {"elbow_flex": MIRROR_ELBOW_TICKS}),
                                          ("ALL_OFF", None, 0)])
        self.assertFalse(any(self.bus.torque.values()))

    def test_mirror_requires_fresh_confirmation_after_preload(self):
        statuses = self.run_mirror([(101, "P"), (101.3, "A"), (102, "P"), (102.3, "A"), (102.8, "S")])
        self.assertTrue(any("A = ARM" in s[2] for s in statuses))
        self.assertEqual(self.bus.writes[0][0], "PRELOAD")
        self.assertEqual(self.bus.writes[1][0], "ALL_OFF")
        self.assertEqual(self.bus.writes[0][2], {"elbow_flex": MIRROR_ELBOW_TICKS})
        self.assertEqual(sum(r == "Torque_Enable" and v == 1 for r, _, v in self.bus.writes), 6)
        self.assertFalse(any(r == "Goal_Position" for r, _, _ in self.bus.writes))
        self.assertFalse(any(self.bus.torque.values()))

    def test_late_power_after_quiet_period_disables_and_locks(self):
        read_pose = trial.read_pose
        def late(bus, enabled):
            if len(bus.writes) == 2 and getattr(late, "verified", False):
                bus.torque["wrist_roll"] = 1
            result = read_pose(bus, enabled)
            if len(bus.writes) == 2:
                late.verified = True
            return result
        with patch.object(trial, "read_pose", late):
            statuses = self.run_mirror([(101, "P"), (101.3, "A"), (102, "P"), (102.3, "A"), (102.5, "S")])
        self.assertIn("PRELOAD FAULT - READ ONLY", statuses[-1][2])
        self.assertFalse(any(self.bus.torque.values()))
        self.assertFalse(any(r == "Torque_Enable" and v == 1 for r, _, v in self.bus.writes))

    def test_bad_preload_readback_releases_all(self):
        self.bus.goals["elbow_flex"] = 2418
        self.bus.allowed = trial.ALL_JOINTS
        with patch.object(self.bus, "sync_write"), self.assertRaisesRegex(RuntimeError, "readback mismatch"):
            trial.preload_current(self.bus, self.bus.positions.copy(), lambda: False)
        self.assertEqual(len(self.bus.writes), 6)
        self.assertTrue(all(reg == "Torque_Enable" and val == 0 for reg, _, val in self.bus.writes))

    def test_unexpected_preload_torque_aborts(self):
        self.bus.allowed = trial.ALL_JOINTS
        self.bus.goals["elbow_flex"] = 2418
        def unexpected(*args, **kwargs):
            self.bus.torque["elbow_flex"] = 1
        with patch.object(self.bus, "sync_write", unexpected), self.assertRaisesRegex(RuntimeError, "torque states"):
            trial.preload_current(self.bus, self.bus.positions.copy(), lambda: False)
        self.assertFalse(any(self.bus.torque.values()))

    def test_transient_power_during_goal_write_is_immediately_disabled(self):
        self.bus.goals["wrist_roll"] = 2010
        send = self.bus.sync_write
        def powered(reg, *args, **kwargs):
            send(reg, *args, **kwargs)
            if reg == "Goal_Position":
                self.bus.torque["wrist_roll"] = 1
        with patch.object(self.bus, "sync_write", powered):
            self.assertIsNone(trial.preload_current(self.bus, self.bus.positions.copy(), lambda: False))
        self.assertFalse(any(self.bus.torque.values()))
        self.assertEqual([w[0] for w in self.bus.writes], ["PRELOAD", "ALL_OFF"])

    def test_sync_zero_followed_by_direct_one_is_latched(self):
        self.bus.allowed = trial.ALL_JOINTS
        self.bus.goals["wrist_roll"] = 2010
        read = self.bus.read
        def delayed(reg, joint, normalize):
            if reg == "Torque_Enable" and joint == "wrist_roll" and len(self.bus.writes) == 2:
                self.bus.torque[joint] = 1
            return read(reg, joint, normalize)
        with patch.object(self.bus, "read", delayed), self.assertRaisesRegex(trial.PreloadStopped, "motor 5"):
            trial.preload_current(self.bus, self.bus.positions.copy(), lambda: False)
        self.assertFalse(any(self.bus.torque.values()))
        self.assertNotIn(("Torque_Enable", "wrist_roll", 1), self.bus.writes)

    def test_no_retry_after_lost_goal_write_ack(self):
        self.bus.allowed = trial.ALL_JOINTS
        self.bus.goals["wrist_roll"] = 2010
        send = self.bus.sync_write
        def lost(reg, *args, **kwargs):
            send(reg, *args, **kwargs)
            if reg == "Goal_Position":
                self.bus.torque["wrist_roll"] = 1
                raise ConnectionError("lost ack")
        with patch.object(self.bus, "sync_write", lost), self.assertRaisesRegex(trial.PreloadStopped, "lost ack"):
            trial.preload_current(self.bus, self.bus.positions.copy(), lambda: False)
        self.assertEqual(sum(reg == "PRELOAD" for reg, _, _ in self.bus.writes), 1)
        self.assertEqual(self.bus.writes[1], ("ALL_OFF", None, 0))
        self.assertFalse(any(self.bus.torque.values()))

    def test_confirmation_cannot_change_from_preload_to_arm_or_back(self):
        with self.assertRaises(trial.ArmBlocked):
            trial.preload_current(self.bus, self.bus.positions, lambda: False, confirmed={"elbow_flex"})
        self.bus.goals["elbow_flex"] = 2035
        with self.assertRaises(trial.ArmBlocked):
            trial.preload_current(self.bus, self.bus.positions, lambda: False, confirmed=set())
        self.assertFalse(self.bus.writes)

    def test_stop_after_goal_write_does_not_skip_off(self):
        self.bus.allowed = trial.ALL_JOINTS
        self.bus.goals["elbow_flex"] = 2035
        with self.assertRaisesRegex(trial.PreloadStopped, "cancelled"):
            trial.preload_current(self.bus, self.bus.positions, lambda: bool(self.bus.writes))
        self.assertEqual(self.bus.writes[1], ("ALL_OFF", None, 0))
        self.assertFalse(any(self.bus.torque.values()))

    def test_live_mirror_stays_open_when_gripper_starts_near_closed_limit(self):
        self.bus.positions["gripper"] = self.bus.goals["gripper"] = 1550
        statuses = self.run_mirror([(101, "P"), (101.3, "A"), (102, "S")],
                                   gamepad=SimpleNamespace(poll=lambda now: NEUTRAL_PAD))
        self.assertTrue(any("BLOCKED: gripper: 1550 ticks | start " in s[2] for s in statuses))
        self.assertFalse(any("READY" in s[2] for s in statuses))
        self.assertFalse(self.bus.writes)
        self.assertFalse(any(self.bus.torque.values()))

    def test_gamepad_ready_without_half_open_gripper(self):
        self.bus.positions["gripper"] = 1700
        statuses = self.run_mirror([(102, "S")], gamepad=SimpleNamespace(poll=lambda now: NEUTRAL_PAD))
        self.assertTrue(any("READY" in s[2] for s in statuses))
        self.assertFalse(self.bus.writes)

    def test_matched_goals_skip_preload(self):
        self.bus.goals["wrist_roll"] += 1
        self.run_mirror([(101, "P"), (101.3, "A"), (102, "S")], stored_elbow=MIRROR_ELBOW_TICKS)
        self.assertFalse(any(reg != "Torque_Enable" for reg, _, _ in self.bus.writes))
        self.assertEqual(sum(v for _, _, v in self.bus.writes), 6)
        self.assertFalse(any(self.bus.torque.values()))

    def test_60_live_uses_clamped_ranges_and_all_axes(self):
        self.bus.calibration["elbow_flex"] = SimpleNamespace(range_min=881, range_max=3058)
        positions = {**self.bus.positions, "elbow_flex": MIRROR_ELBOW_TICKS}
        bounds = trial.mirror_pose(self.env, self.rows, self.bus, positions, 682)
        for j, (_, (low, high)) in bounds.items():
            cal = self.bus.calibration[j]
            self.assertGreaterEqual(low, max(positions[j] - 682, cal.range_min + 55))
            self.assertLessEqual(high, min(positions[j] + 682, cal.range_max - 55))
        self.assertLess(bounds["elbow_flex"][1][0], MIRROR_ELBOW_TICKS - 341)
        self.assertLess(bounds["elbow_flex"][1][1], MIRROR_ELBOW_TICKS + 341)
        with self.assertRaisesRegex(trial.ArmBlocked, r"elbow_flex: 2892 ticks \| start "):
            trial.mirror_pose(self.env, self.rows, self.bus, {**positions, "elbow_flex": 2892}, 682)
        self.bus.positions["shoulder_pan"] = self.bus.goals["shoulder_pan"] = 2121
        statuses = self.run_mirror([(101, "P"), (101.3, "A"), (102, "R"), (102.8, "S")],
                                   stored_elbow=MIRROR_ELBOW_TICKS, drag=True, wide_degrees=60)
        self.assertTrue(any("SIX AXES +/-60 deg" in s[2] for s in statuses))
        self.assertTrue(all("[FIXED]" not in s[2] for s in statuses))
        self.assertTrue(any(reg == "Goal_Position" for reg, _, _ in self.bus.writes))
        self.assertFalse(any(self.bus.torque.values()))

    def test_unexpected_motor_1_torque_latches_read_only(self):
        def unexpected(*args, **kwargs):
            self.bus.torque["shoulder_pan"] = 1
        with patch.object(self.bus, "sync_write", unexpected):
            statuses = self.run_mirror([(101, "P"), (101.3, "A"), (102, "P"), (102.3, "A"), (102.5, "S")])
        self.assertIn("PRELOAD FAULT - READ ONLY", statuses[-1][2])
        self.assertEqual(len(self.bus.writes), 6)
        self.assertTrue(all(reg == "Torque_Enable" and v == 0 for reg, _, v in self.bus.writes))
        self.assertFalse(any(self.bus.torque.values()))

    def test_unverified_release_is_not_a_recoverable_stop(self):
        self.bus.goals["shoulder_pan"] = 2100
        with patch.object(self.bus, "sync_write"), patch.object(self.bus, "write", side_effect=OSError):
            with self.assertRaisesRegex(RuntimeError, "Torque-off unconfirmed") as error:
                trial.preload_current(self.bus, self.bus.positions.copy(), lambda: False)
        self.assertNotIsInstance(error.exception, trial.PreloadStopped)

    def test_relative_slider_regression_motor_1(self):
        bounds = (0.0, 0.171847803)
        center = 0.0859239015
        target = trial.relative_target("shoulder_pan", -0.0192, center, bounds)
        self.assertTrue(0 < target < center)
        for value, expected in ((-1, 0.0), (0, 0.07), (1, bounds[1])):
            self.assertAlmostEqual(trial.relative_target("shoulder_pan", value, 0.07, bounds), expected)
        for value in (1.01, -1.01, float("nan"), float("inf")):
            with self.assertRaises(RuntimeError):
                trial.relative_target("shoulder_pan", value, center, bounds)

    def test_mirror_slider_moves_and_returns_without_changing_ui_limits(self):
        self.bus.positions["shoulder_pan"] = self.bus.goals["shoulder_pan"] = 2121
        self.run_mirror([(101, "P"), (101.3, "A"), (102, "R"), (102.8, "S")],
                        stored_elbow=MIRROR_ELBOW_TICKS, drag=True)
        goals = [(j, v) for reg, j, v in self.bus.writes if reg == "Goal_Position"]
        self.assertTrue(goals)
        self.assertTrue(all(j == "shoulder_pan" and 2065 <= v <= 2121 for j, v in goals))
        self.assertEqual(goals[0], ("shoulder_pan", 2120))
        self.assertEqual(goals[-1], ("shoulder_pan", 2121))
        self.assertFalse(any(self.bus.torque.values()))

    def test_locked_elbow_ignores_drag_and_return(self):
        statuses = self.run_mirror([(101, "P"), (101.3, "A"), (102, "R"), (102.8, "S")],
                                   stored_elbow=MIRROR_ELBOW_TICKS, drag=True, hold_motor_3=True)
        writes = [j for reg, j, v in self.bus.writes if reg == "Goal_Position"]
        self.assertIn("shoulder_pan", writes)
        self.assertNotIn("elbow_flex", writes)
        self.assertTrue(any("3 elbow_flex [FIXED]" in s[2] for s in statuses))
        self.assertFalse(any(self.bus.torque.values()))

    def test_only_elbow_accepts_slider_commands(self):
        statuses = self.run_mirror([(101, "P"), (101.3, "A"), (102, "R"), (102.8, "S")],
                                   stored_elbow=MIRROR_ELBOW_TICKS, drag=True, only_motor_3=True)
        writes = [(j, v) for reg, j, v in self.bus.writes if reg == "Goal_Position"]
        self.assertEqual({j for j, v in writes}, {"elbow_flex"})
        self.assertTrue(any(v < MIRROR_ELBOW_TICKS for j, v in writes))
        self.assertEqual(writes[-1][1], MIRROR_ELBOW_TICKS)
        self.assertTrue(any(s[2].count("[FIXED]") == 5 for s in statuses))
        self.assertFalse(any(self.bus.torque.values()))

    def test_gamepad_cancels_arm_if_a_stick_leaves_neutral_after_review(self):
        self.run_mirror([(101, "P"), (101.3, "A"), (102, "S")],
                        stored_elbow=MIRROR_ELBOW_TICKS,
                        gamepad=SimpleNamespace(poll=lambda now: (
                            NEUTRAL_PAD if now < 101.15 else NEUTRAL_PAD | {RX: 1.0}
                        )))
        self.assertEqual(self.bus.writes, [])

    def test_gamepad_drives_only_selected_axis_and_releases_on_disconnect(self):
        def poll(now):
            if now >= 102:
                return None
            return NEUTRAL_PAD | {X: 1.0} if now > 101.5 else NEUTRAL_PAD

        self.run_mirror([(101, "P"), (101.3, "A")], stored_elbow=MIRROR_ELBOW_TICKS,
                        drag=True, gamepad=SimpleNamespace(poll=poll))
        goals = [(j, v) for reg, j, v in self.bus.writes if reg == "Goal_Position"]
        self.assertTrue(goals)
        self.assertEqual({j for j, _ in goals}, {"wrist_roll"})
        self.assertTrue(all(1992 <= v <= 2104 for _, v in goals))
        for joint in trial.ALL_JOINTS:
            self.assertIn(("Torque_Enable", joint, 0), self.bus.writes)
        self.assertFalse(any(self.bus.torque.values()))

    def run_mirror(self, events, move_again=False, stored_elbow=2418, drag=False, hold_motor_3=False,
                   only_motor_3=False, wide_degrees=0, gamepad=None):
        statuses = []
        self.bus.allowed = trial.ALL_JOINTS
        self.bus.calibration["elbow_flex"] = SimpleNamespace(range_min=881, range_max=3058)
        self.bus.goals["elbow_flex"] = stored_elbow
        self.bus.positions["elbow_flex"] = 2700
        clock = SimpleNamespace(t=100.)
        def sleep(interval):
            clock.t += max(0.001, interval)

        @contextlib.contextmanager
        def viewer(model, data, key_callback):
            def sync():
                index = model.actuator("shoulder_pan").id
                self.assertEqual(tuple(model.actuator_ctrlrange[index]), (-1.0, 1.0))
                if drag and 101.5 < clock.t < 101.9:
                    data.ctrl[index] = -0.0192 if clock.t < 101.7 else -1
                    if hold_motor_3:
                        data.ctrl[model.actuator("elbow_flex").id] = 1
                    if only_motor_3:
                        data.ctrl[:] = -1
                if clock.t > 100.2 and not (only_motor_3 and self.bus.torque["elbow_flex"]):
                    self.bus.positions["elbow_flex"] = (
                        2800 if move_again and clock.t > 101.15 else MIRROR_ELBOW_TICKS
                    )
                if events and clock.t >= events[0][0]:
                    key = events.pop(0)[1]
                    if key == "P" and clock.t < 101.2:
                        self.assertEqual(self.bus.writes, [])
                        self.assertTrue(all(v == 0 for v in data.ctrl))
                        self.assertAlmostEqual(data.qpos[model.jnt_qposadr[model.joint("elbow_flex").id]],
                                               (MIRROR_ELBOW_TICKS - 1969.5) * 2 * trial.math.pi / 4095)
                    key_callback(ord(key))
            yield SimpleNamespace(sync=sync, lock=contextlib.nullcontext, set_texts=statuses.append,
                                  is_running=lambda: clock.t < 103)

        with patch.object(mujoco.viewer, "launch_passive", viewer), contextlib.redirect_stdout(io.StringIO()), \
                patch.object(trial, "time", SimpleNamespace(monotonic=lambda: clock.t, sleep=sleep)):
            trial.global_trial_viewer(self.env, self.rows, self.bus, six_axis=True, from_current=True,
                                      hold_motor_3=hold_motor_3, only_motor_3=only_motor_3,
                                      wide_degrees=wide_degrees, gamepad=gamepad)
        self.assertEqual(events, [])
        return statuses

    def test_bad_preload_no_writes(self):
        self.bus.goals["gripper"] = 0
        with self.assertRaises(trial.ArmBlocked):
            trial.global_trial_viewer(self.env, self.rows, self.bus, wrist_pair=True)
        self.assertEqual(self.bus.writes, [])

    def test_slider_roundoff_and_real_reset(self):
        limits = (-0.2271739142705731, 0.12189193612829284)
        for value, expected in ((-0.2272, limits[0]), (0.1219, limits[1]), (0.1, 0.1)):
            self.assertEqual(trial.bounded_slider("wrist_roll", value, limits), expected)
        for value in (0.13, -0.23, float("nan"), float("inf")):
            with self.assertRaisesRegex(RuntimeError, "wrist_roll"):
                trial.bounded_slider("wrist_roll", value, limits)
        with self.assertRaisesRegex(RuntimeError, "gripper"):
            trial.bounded_slider("gripper", 0.0, (0.81, 0.93))

    def test_pair_only_slew_return_stop(self):
        self.exercise_trial(False)

    def test_six_axis_slew_return_stop(self):
        self.exercise_trial(True)

    def test_six_axis_15_both_ends_return_stop(self):
        self.exercise_trial(True, extended=True)

    def test_six_axis_15_rejects_insufficient_travel(self):
        self.bus.calibration["shoulder_pan"] = SimpleNamespace(range_min=1950, range_max=2146)
        with self.assertRaisesRegex(trial.ArmBlocked, "insufficient calibrated travel"):
            trial.global_trial_viewer(self.env, self.rows, self.bus, six_axis=True, extended=True)
        self.assertEqual(self.bus.writes, [])

    def test_six_axis_15_preserves_tracking_error_stop(self):
        with self.assertRaisesRegex(RuntimeError, "shoulder_lift: feedback"):
            self.exercise_trial(True, inject_fault=True, extended=True)
        self.assertFalse(any(self.bus.torque.values()))

    def test_six_axis_30_both_ends_return_stop(self):
        wrist = "wrist_flex"
        self.bus.calibration[wrist] = SimpleNamespace(range_min=1191, range_max=3202)
        self.bus.positions[wrist], self.bus.goals[wrist] = 2912, 2899
        self.exercise_trial(True, wide=True)

    def test_six_axis_30_rejects_changed_preload(self):
        with self.assertRaisesRegex(trial.ArmBlocked, "Stored goals changed"):
            with trial.armed_joints(self.bus, trial.ALL_JOINTS, self.bus.positions, trial.Event(),
                                    expected_goals={**self.bus.goals, "gripper": 2012}):
                self.fail("Torque enabled with a different goal")
        self.assertEqual(self.bus.writes, [])

    def test_six_axis_30_stuck_joint_freezes_then_releases_all(self):
        original_write = self.bus.write
        original_update = trial.FollowGuard.update
        hold_write_counts = []

        def stuck_write(reg, joint, value, normalize):
            position = self.bus.positions[joint]
            original_write(reg, joint, value, normalize)
            if joint == "elbow_flex":
                self.bus.positions[joint] = position

        def record_hold(guard, goals, positions, now):
            steps = original_update(guard, goals, positions, now)
            if not any(steps.values()):
                hold_write_counts.append(len(self.bus.writes))
            return steps

        with patch.object(self.bus, "write", stuck_write), patch.object(trial.FollowGuard, "update", record_hold):
            with self.assertRaisesRegex(RuntimeError, "elbow_flex: feedback hold timeout"):
                self.exercise_trial(True, wide=True)
        goals = [(j, v) for reg, j, v in self.bus.writes if reg == "Goal_Position"]
        self.assertEqual(max(v for j, v in goals if j == "elbow_flex"), 2048 + trial.FOLLOW_HOLD_TICKS)
        self.assertGreater(len(hold_write_counts), 1)
        self.assertEqual(len(set(hold_write_counts)), 1)
        self.assertFalse(any(self.bus.torque.values()))

    def test_six_axis_feedback_fault_stops_all(self):
        with self.assertRaisesRegex(RuntimeError, "shoulder_lift.*feedback left the test envelope"):
            self.exercise_trial(True, inject_fault=True)
        self.assertFalse(any(self.bus.torque.values()))
        for joint in trial.ALL_JOINTS:
            self.assertIn(("Torque_Enable", joint, 0), self.bus.writes)

    def test_six_axis_bad_arm_alignment_no_writes(self):
        self.bus.goals["wrist_flex"] = 2899
        self.bus.positions["wrist_flex"] = 2786
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertFalse(print_stored_goal_screen(self.bus, six_axis=True))
        with self.assertRaisesRegex(trial.ArmBlocked, "wrist_flex"):
            trial.global_trial_viewer(self.env, self.rows, self.bus, six_axis=True)
        self.assertEqual(self.bus.writes, [])

    def exercise_trial(self, six_axis, inject_fault=False, extended=False, wide=False):
        if six_axis:
            self.bus.allowed = trial.ALL_JOINTS
        self.bus.positions["wrist_roll"] = self.bus.goals["wrist_roll"] = 2017
        initial = self.bus.positions.copy()
        stored = self.bus.goals.copy()
        clock = SimpleNamespace(t=100.)
        statuses = []
        samples = []
        read_pose = trial.read_pose

        def record_pose(bus, enabled):
            if enabled:
                samples.append(clock.t)
            return read_pose(bus, enabled)

        def sleep(interval):
            clock.t += max(interval, 0.001)

        @contextlib.contextmanager
        def viewer(model, data, key_callback):
            reset = 121 if wide else 111 if extended else 102
            stop = reset + (8 if wide else 4 if extended else 2)
            events = [(100, "A"), (reset, "R"), (stop, "S")]
            def sync():
                if events and clock.t >= events[0][0]:
                    key_callback(ord(events.pop(0)[1]))
                if 100.2 < clock.t < reset:
                    if inject_fault:
                        self.bus.positions["shoulder_lift"] = initial["shoulder_lift"] + 80
                    for j in self.bus.allowed:
                        index = model.actuator(j).id
                        edge = 0 if ((wide and clock.t > 108) or (extended and clock.t > 104)) else 1
                        data.ctrl[index] = float(format(model.actuator_ctrlrange[index, edge], ".4g"))
            yield SimpleNamespace(sync=sync, lock=contextlib.nullcontext, set_texts=statuses.append,
                                  is_running=lambda: clock.t < stop + 1)

        with patch.object(mujoco.viewer, "launch_passive", viewer), contextlib.redirect_stdout(io.StringIO()) as log, \
                patch.object(trial, "read_pose", record_pose), \
                patch.object(trial, "time", SimpleNamespace(monotonic=lambda: clock.t, sleep=sleep)):
            trial.global_trial_viewer(self.env, self.rows, self.bus, wrist_pair=not six_axis,
                                      six_axis=six_axis, extended=extended, wide=wide)
        self.assertIn("ARMED", statuses[-1][2])
        self.assertIn("TICKS AFTER OFF +250ms:", log.getvalue())
        self.assertIn("TICKS SUMMARY id=5 start=2017", log.getvalue())
        self.assertIn("TICKS SUMMARY id=6 start=2011", log.getvalue())
        self.assertNotIn("span=0 ", log.getvalue())
        self.assertFalse(any(self.bus.torque.values()))
        if six_axis:
            hz = (len(samples) - 1) / (samples[-1] - samples[0])
            self.assertAlmostEqual(hz, 60, delta=0.5)
        for joint in self.bus.allowed:
            start = initial[joint]
            step, limit = (2, 56) if six_axis or joint == "gripper" else (4, 113)
            if six_axis:
                step = 2
            if extended:
                limit = 170
            if wide:
                limit = 341
            self.assertIn(f"TICKS SUMMARY id={self.bus.motors[joint].id} start={start}", log.getvalue())
            goals = [stored[joint]] + [v for reg, j, v in self.bus.writes if j == joint and reg == "Goal_Position"]
            self.assertGreater(max(goals), start)
            self.assertLessEqual(max(goals) - start, limit)
            if extended:
                self.assertEqual((min(goals), max(goals)), (start - 170, start + 170))
            if wide:
                if joint == "wrist_flex":
                    self.assertLessEqual(max(goals), 3128)
                else:
                    self.assertGreaterEqual(max(goals), start + 340)
                self.assertGreaterEqual(min(goals), start - 341)
                self.assertLessEqual(min(goals), start - 340)
            self.assertEqual(goals[-1], stored[joint])
            self.assertTrue(all(abs(a - b) <= step for a, b in zip(goals, goals[1:])))
            if six_axis:
                self.assertEqual(max(abs(a - b) for a, b in zip(goals, goals[1:])), step)
