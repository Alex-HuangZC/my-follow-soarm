"""Run with PYTHONPATH=scripts python -m unittest discover -s tests."""

import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from check_gripper_preload import FOLLOWER, probe
from simtoreal import JOINTS, snapshot


class FakeFollower:
    def __init__(self):
        self.port = FOLLOWER
        self.motors = {name: SimpleNamespace(id=i) for i, name in enumerate(JOINTS, 1)}
        self.calibration = dict.fromkeys(JOINTS, SimpleNamespace(range_min=0, range_max=4095))
        self.calibration["gripper"] = SimpleNamespace(range_min=1553, range_max=2994)
        self.registers = {reg: dict.fromkeys(JOINTS, value) for reg, value in {
            "Model_Number": 777, "Operating_Mode": 0, "Torque_Enable": 0, "Goal_Position": 0,
            "Present_Position": 2011, "Status": 0, "Firmware_Major_Version": 3,
            "Firmware_Minor_Version": 10, "Min_Position_Limit": 1553,
            "Max_Position_Limit": 2994, "Torque_Limit": 500,
        }.items()}
        self.writes = []

    def sync_read(self, name, **kwargs):
        return self.registers[name].copy()

    def read(self, name, joint, **kwargs):
        return self.registers[name][joint]

    def write(self, name, joint, value, **kwargs):
        self.writes.append((name, joint, value))
        self.registers[name][joint] = value
        if name == "Goal_Position":
            self.registers["Torque_Enable"][joint] = 1


class InitializationTest(unittest.TestCase):
    def setUp(self):
        self.bus = FakeFollower()
        self.stop = Mock()
        self.stop.wait.return_value = self.stop.is_set.return_value = False

    def test_preview_ignores_zero_goal_and_never_writes(self):
        actual, stored, _ = snapshot(self.bus)
        self.assertEqual((actual["gripper"], stored["gripper"]), (2011, 0))
        self.assertFalse(self.bus.writes)

    def test_preload_uses_live_position_and_disables(self):
        self.bus.registers["Present_Position"]["gripper"] = 1978
        probe(self.bus, self.stop)
        self.assertEqual(self.bus.writes, [
            ("Goal_Position", "gripper", 1978), ("Torque_Enable", "gripper", 0)])

    def test_lost_write_ack_still_disables(self):
        write = self.bus.write
        def lost_ack(name, *args, **kwargs):
            write(name, *args, **kwargs)
            if name == "Goal_Position":
                raise ConnectionError("lost ack")
        with patch.object(self.bus, "write", lost_ack), self.assertRaises(ConnectionError):
            probe(self.bus, self.stop)
        self.assertEqual(self.bus.writes[-1], ("Torque_Enable", "gripper", 0))

    def test_invalid_start_never_writes(self):
        for name, value in (("Torque_Enable", 1), ("Status", 1), ("Present_Position", 2700),
                            ("Goal_Position", 2000), ("Operating_Mode", 1), ("Torque_Limit", 1000)):
            with self.subTest(register=name):
                bus = FakeFollower()
                bus.registers[name]["gripper"] = value
                with self.assertRaises(RuntimeError):
                    probe(bus, self.stop)
                self.assertFalse(bus.writes)

    def test_interrupted_or_moving_never_writes(self):
        self.stop.wait.return_value = True
        with self.assertRaises(RuntimeError):
            probe(self.bus, self.stop)
        self.stop.wait.return_value = False
        read = self.bus.read
        def moved(name, *args, **kwargs):
            return 2020 if name == "Present_Position" else read(name, *args, **kwargs)
        with patch.object(self.bus, "read", moved), self.assertRaises(RuntimeError):
            probe(self.bus, self.stop)
        self.assertFalse(self.bus.writes)
