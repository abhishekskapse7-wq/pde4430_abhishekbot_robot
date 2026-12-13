"""Offline trials with generated laser returns, independent of arena layouts."""

from math import atan2, cos, dist, sin
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock

import numpy as np
from test_sphere import scan

from abhishekbot_perception.approach import STANDOFF, approach, to_map
from abhishekbot_perception.search import stable


def observe(distance, angle=0):
    """Simulate five pairs of rays through the two sphere sections."""
    def laser(low, i):
        return scan([(distance*cos(angle), distance*sin(angle),
                      0.14967 if low else 0.29732)], low=low, seed=i)
    return stable([(laser(False, i), laser(True, i)) for i in range(5)])


class TestApproach(unittest.TestCase):
    def setUp(self):
        self.pose = (0., 0., 0.)
        self.cells = np.zeros((180, 180), dtype=np.int8)
        info = NS(width=180, height=180, resolution=0.05,
                  origin=NS(position=NS(x=-4.5, y=-4.5)))
        self.nav = Mock()
        self.nav.grid = NS(info=info, data=self.cells.ravel())

    def test_follows_different_live_bearings_and_robot_headings(self):
        rng = np.random.default_rng(13)
        for _ in range(12):
            pose = (0., 0., rng.uniform(-3., 3.))
            match = observe(rng.uniform(1.6, 2.7), rng.uniform(-0.8, 0.8))
            target = to_map(pose, match[0])
            self.nav.reset_mock()
            self.nav.observe.side_effect = lambda: (
                self.nav.move.call_args.args[0], observe(STANDOFF), None)
            approach(self.nav, pose, match)
            self.nav.move.assert_called_once()
            gx, gy, yaw = self.nav.move.call_args.args[0]
            self.assertAlmostEqual(dist((gx, gy), target), STANDOFF)
            self.assertAlmostEqual(cos(yaw-atan2(target[1]-gy, target[0]-gx)), 1.)
            self.assertIn('APPROACH VERIFIED', self.nav.info.call_args.args[0])

    def test_no_motion_without_both_sensors(self):
        for match in (None, (observe(2.)[0], 2)):
            with self.assertRaisesRegex(RuntimeError, 'Provisional'):
                approach(self.nav, self.pose, match)
        self.nav.move.assert_not_called()

    def test_blocked_or_unknown_corridor(self):
        for value in (100, -1):
            self.cells[:, 100:102] = value
            with self.assertRaisesRegex(RuntimeError, 'No clear'):
                approach(self.nav, self.pose, observe(2.2))
        self.nav.move.assert_not_called()

    def test_already_close_does_not_drive(self):
        match = observe(STANDOFF)
        self.nav.observe.return_value = (self.pose, match, None)
        approach(self.nav, self.pose, match)
        self.nav.move.assert_not_called()
        self.nav.observe.assert_called_once()

    def test_missing_or_shifted_target_after_nav2(self):
        for after in (None, observe(STANDOFF)):
            self.nav.reset_mock()
            self.nav.observe.return_value = (self.pose, after, None)
            with self.assertRaisesRegex(RuntimeError, 'Stopped'):
                approach(self.nav, self.pose, observe(2.2))
            self.nav.move.assert_called_once()

    def test_reject_close_or_off_axis_observation(self):
        for match in (observe(0.70), observe(STANDOFF, 0.55)):
            self.nav.observe.return_value = (self.pose, match, None)
            with self.assertRaisesRegex(RuntimeError, 'outside approach tolerances'):
                approach(self.nav, self.pose, match)
        self.nav.move.assert_not_called()
