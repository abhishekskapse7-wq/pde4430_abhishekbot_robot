"""Check the blue load envelope and bay-relative placement independently of ROS."""

from math import cos, pi, sin
import unittest
import numpy as np

from test_sphere import scan
from abhishekbot_perception.approach import to_map
from abhishekbot_perception.bay import Opening
from abhishekbot_perception.blue_pick import FINGERS, LIFT, RAILS, REACH
from abhishekbot_perception.blue_delivery import (
    bay_goals, clear_rear, footprint, fork_loaded, inside, sphere_returns)


class DeliveryTest(unittest.TestCase):
    """Synthetic geometric checks for the blue-only delivery."""

    def test_load(self):
        q = {j: .114 for j in RAILS}
        q.update({j: .055 for j in FINGERS})
        q[LIFT] = .0099
        self.assertTrue(fork_loaded(q))
        for j in q:
            self.assertFalse(fork_loaded({**q, j: 0.}))

    def test_rotated_bay(self):
        for yaw in (0., pi/2, -2.1):
            b = Opening(-.13, 1.83, yaw, .95, 1.3)
            outside, drop = bay_goals(b)
            self.assertFalse(inside(b, to_map(outside, (REACH, 0))))
            self.assertTrue(inside(b, to_map(drop, (REACH, 0))))
            self.assertFalse(inside(b, to_map(drop, (.28, 0))))
            self.assertFalse(inside(b, to_map(drop, (REACH, .19))))
        with self.assertRaises(RuntimeError):
            bay_goals(Opening(0., 0., 0., .73, 1.2))

    def test_outline(self):
        border = footprint(True)
        for a in np.linspace(-pi, pi, 360):
            x, y = REACH+.3*cos(a), .3*sin(a)
            for (i, j), (k, l) in zip(border, border[1:]+border[:1]):
                self.assertGreaterEqual((k-i)*(y-j)-(l-j)*(x-i), 0.)

    def test_scan(self):
        for h, r, offset in [(False, .296, -.095), (True, .134, .083)]:
            msg = scan([(REACH, 0, r)], low=h)
            mask = sphere_returns(msg, offset)
            self.assertTrue(mask.any())
            middle = len(mask)//2
            msg.ranges[middle] = .10
            self.assertFalse(sphere_returns(msg, offset)[middle])

    def test_reverse(self):
        msg = scan()
        self.assertFalse(clear_rear(msg))
        msg.ranges[:] = 2.
        self.assertTrue(clear_rear(msg))
        msg.ranges[0] = .32
        self.assertFalse(clear_rear(msg))
