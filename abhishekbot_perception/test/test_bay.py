"""Generate test walls in different poses without using an assessment layout."""

from math import cos, sin
from types import SimpleNamespace as NS
import unittest

import numpy as np

from abhishekbot_perception.bay import find_bays


def example(angles, obstruction=None, origin_yaw=0.0, missing_back=False):
    """Rasterise one or more independent U shapes with a one metre entrance."""
    cells = np.zeros((110, 120*max(1, len(angles))), dtype=np.int8)
    res = 0.05
    y, x = (np.indices(cells.shape)+0.5)*res
    for i, angle in enumerate(angles):
        dx, dy = x-(2.5+6*i), y-2.6
        u = dx*cos(angle) + dy*sin(angle)
        v = abs(dy*cos(angle) - dx*sin(angle))
        sides = (v >= 0.5) & (v < 0.6) & (u >= 0) & (u < 1.3)
        cells[sides] = 100
        if not missing_back:
            cells[(v < 0.6) & (u > 1.2) & (u < 1.3)] = 100
        if obstruction is not None:
            cells[(abs(u) < 0.08) & (v < 0.3)] = obstruction
    origin = NS(position=NS(x=-0.9, y=0.4),
                orientation=NS(x=0., y=0., z=sin(origin_yaw/2), w=cos(origin_yaw/2)))
    return NS(info=NS(width=x.shape[1], height=x.shape[0], resolution=res, origin=origin),
              data=cells.ravel())


class TestBay(unittest.TestCase):
    def test_unseen_headings(self):
        for angle in np.linspace(-np.pi, np.pi, 29):
            with self.subTest(angle=angle):
                bay, = find_bays(example([angle]))
                self.assertAlmostEqual(bay.x, 2.5-0.9, delta=0.09)
                self.assertAlmostEqual(bay.y, 2.6+0.4, delta=0.09)
                self.assertAlmostEqual(bay.width, 1., delta=0.10)
                self.assertGreater(cos(angle-bay.yaw), 0.995)

    def test_rotated_map_origin(self):
        bay, = find_bays(example([0.], origin_yaw=np.pi/2))
        self.assertAlmostEqual(bay.x, -0.9-2.6, delta=0.06)
        self.assertAlmostEqual(bay.y, 0.4+2.5, delta=0.06)
        self.assertAlmostEqual(bay.yaw, np.pi/2, delta=0.04)

    def test_missing_or_blocked_entrance(self):
        for value in (-1, 100):
            self.assertFalse(find_bays(example([0.], obstruction=value)))

    def test_rejects_missing_back_and_empty_map(self):
        self.assertFalse(find_bays(example([0.], missing_back=True)))
        self.assertFalse(find_bays(example([])))

    def test_two_openings_are_ambiguous(self):
        self.assertEqual(len(find_bays(example([0., 1.2]))), 2)
