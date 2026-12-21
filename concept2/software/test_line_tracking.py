"""Offline checks for the Straight line tracking option; never opens a serial port."""
import math
import unittest
from threading import Event
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

import compact_control as control


class FeedbackBus:
    ranges = ((0, 4095),) * 4

    def __init__(self, initial):
        self.initial = initial
        self.commands = []

    def read(self):
        return self.commands[-1] if self.commands else self.initial

    def send(self, commands):
        self.commands.append(tuple(tick for _, tick, _ in commands))


class LineTrackingTests(unittest.TestCase):
    def setUp(self):
        self.settings = tuple(control.Calibration(2048, -45, 45, False) for _ in range(4))
        self.target = np.full(4, 20.0)
        self.trajectory = SimpleNamespace(poses=[self.target], duration=0, normal=None,
                                          sample=lambda _: self.target)
        self.bus = FeedbackBus(self.ticks(np.full(4, 10.0)))
        self.stop = Event()

    def ticks(self, angles):
        return tuple(c.ticks(q) for c, q in zip(self.settings, angles))

    def follow(self, **kwargs):
        return control.follow_line(self.bus, self.settings, self.trajectory, 10, self.stop,
                                   lambda _: None, **kwargs)

    def test_default_holds_on_tracking_error(self):
        with self.assertRaisesRegex(control.RangeError, 'tracking error exceeded 7'):
            self.follow()
        self.assertEqual(self.bus.commands, [self.bus.initial])

    def test_opt_in_continues_and_confirms_endpoint(self):
        with patch.object(control, 'check_tabletop') as tabletop:
            pose = self.follow(ignore_tracking_error=True)
        self.assertEqual(self.bus.commands, [self.ticks(self.target)])
        tabletop.assert_called()
        np.testing.assert_allclose(pose, self.target, atol=0.1)

    def test_opt_in_still_checks_joint_limits(self):
        self.bus.initial = self.ticks([55, 10, 10, 10])
        with self.assertRaisesRegex(control.RangeError, 'left its calibrated range'):
            self.follow(ignore_tracking_error=True)

    def test_opt_in_still_checks_face_alignment(self):
        self.trajectory.normal = np.array([1., 0., 0.])
        tilt = math.radians(15)
        with patch.object(control, 'tool_normal', return_value=np.array([math.cos(tilt), math.sin(tilt), 0])):
            with self.assertRaisesRegex(control.RangeError, 'Face alignment error'):
                self.follow(ignore_tracking_error=True)

    def test_opt_in_still_holds_when_stopped(self):
        self.stop.set()
        self.follow(ignore_tracking_error=True)
        self.assertEqual(self.bus.commands, [self.bus.initial])

    def test_opt_in_still_holds_on_tabletop_violation(self):
        with patch.object(control, 'check_tabletop', side_effect=control.RangeError('Tabletop blocked')):
            with self.assertRaisesRegex(control.RangeError, 'Tabletop blocked'):
                self.follow(ignore_tracking_error=True)
        self.assertEqual(self.bus.commands, [self.bus.initial])


if __name__ == '__main__':
    unittest.main()
