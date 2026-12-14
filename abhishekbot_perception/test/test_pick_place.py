"""Synthetic LiDAR pairs, jaw measurements and rotated bay examples."""

from math import pi
from types import SimpleNamespace as NS
import unittest

import numpy as np
from test_sphere import scan
from abhishekbot_perception.pick_place import delivery_goals
from abhishekbot_perception.small_objects import candidates, clear_area, grip_ok, payload_mask


class TestPickup(unittest.TestCase):
    def test_small_sphere(self):
        for x in (.210, .5, 1., 2.5):
            low = scan([(x, .003, .08)], low=True)
            centre, = candidates(scan(), low, 'small_sphere')
            np.testing.assert_allclose(centre, [x, .003], atol=.008)
            self.assertFalse(list(candidates(scan(), low, 'cylinder')))

    def test_cylinder_needs_both_planes(self):
        for x in (.224, .55, 1.6, 2.4):
            objects = [(x, -.003, .10)]
            upper, low = scan(objects), scan(objects, low=True)
            centre, = candidates(upper, low, 'cylinder')
            np.testing.assert_allclose(centre, [x, -.003], atol=.008)
            self.assertFalse(list(candidates(upper, low, 'small_sphere')))

    def test_map_rejects_post(self):
        cells = np.zeros((50, 50))
        origin = NS(position=NS(x=-1., y=-1.), orientation=NS(z=0., w=1.))
        grid = NS(data=cells.ravel(), info=NS(width=50, height=50, resolution=.05, origin=origin))
        self.assertTrue(clear_area(grid, [0., 0.], .16))
        for value in (100, -1):
            cells[21, 21] = value
            self.assertFalse(clear_area(grid, [0., 0.], .16))

    def test_grip_requires_both_jaws(self):
        self.assertTrue(grip_ok([.029, .031]))
        for pair in ([0., 0.], [.052, .052], [.032, .046], [.051, .009]):
            self.assertFalse(grip_ok(pair))

    def test_footprint_filter(self):
        self.assertFalse(payload_mask(scan([(1., 0., .1)]), -.095).any())
        self.assertTrue(payload_mask(scan([(.224, 0., .1)]), -.095).any())

    def test_placement_follows_bay_orientation(self):
        bay = NS(width=.97, depth=1.2, x=1.4, y=-.7, yaw=pi/2)
        a, b = delivery_goals(bay)
        self.assertLess(a[1], bay.y)
        self.assertGreater(b[1], bay.y)
        self.assertAlmostEqual(b[0], bay.x)
        bay.width = .52
        with self.assertRaises(RuntimeError):
            delivery_goals(bay)
