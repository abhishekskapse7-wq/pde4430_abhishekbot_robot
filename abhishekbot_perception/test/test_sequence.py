"""Check the two release poses in differently oriented detected bays."""

from math import cos, sin
import unittest

import numpy as np

from abhishekbot_perception.bay import Opening
from abhishekbot_perception.pick_place import bay_frame, delivery_goals, inside_bay


class SequenceTests(unittest.TestCase):
    def test_slots_do_not_overlap(self):
        for yaw in np.linspace(-np.pi, np.pi, 13):
            bay = Opening(-.6, 1.5, yaw, .95, 1.30)
            positions = []
            for deep, reach in [(True, .21), (False, .224)]:
                start, drop = delivery_goals(bay, deep)
                self.assertFalse(inside_bay(bay, start))
                centre = (drop[0]+reach*cos(yaw), drop[1]+reach*sin(yaw))
                self.assertTrue(inside_bay(bay, centre))
                positions.append(bay_frame(bay, centre)[0])
            self.assertGreater(positions[0]-positions[1], .30)

    def test_rejects_strip_and_side_walls(self):
        bay = Opening(0., 0., 0., .95, 1.3)
        for xy in [(0., 0.), (.12, 0.), (.5, .44), (.5, -.44), (1.28, 0.)]:
            self.assertFalse(inside_bay(bay, xy))

    def test_short_bay(self):
        with self.assertRaises(RuntimeError):
            delivery_goals(Opening(0., 1., 1., .95, .9), True)
