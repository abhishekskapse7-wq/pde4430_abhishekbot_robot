"""Offline tests for the viewpoint and stationary observation rules."""

from math import pi
from types import SimpleNamespace as NS
import unittest

import numpy as np
from test_sphere import scan

from abhishekbot_perception.search import choose_view, stable, to_map


class TestSearch(unittest.TestCase):
    def setUp(self):
        self.cost = np.zeros((100, 100), dtype=int)
        info = NS(width=100, height=100, resolution=0.05,
                  origin=NS(position=NS(x=-2.5, y=-2.5)))
        self.grid = NS(info=info, data=self.cost.ravel())

    def view(self):
        return choose_view(self.grid, (0, 0, 0), [(0, 0)])

    def test_changes_direction_around_obstacle(self):
        self.assertAlmostEqual(self.view()[1], 0)
        self.cost[49:52, 62:65] = 100
        self.assertGreater(abs(self.view()[1]), 0.4)

    def test_unknown_space_stops_search(self):
        self.cost[:] = -1
        self.assertIsNone(self.view())

    def test_rejects_inconsistent_detections(self):
        pairs = [(scan([(1.8, 0.1, 0.29732)], seed=i),
                  scan([(1.8, 0.1, 0.14967)], low=True, seed=i)) for i in range(5)]
        self.assertIsNone(stable(pairs[:4]))
        self.assertEqual(stable(pairs)[1], 5)
        self.assertIsNone(stable([(u, scan(low=True)) for u, _ in pairs]))
        pairs[1] = scan([(1.4, 0.1, 0.29732)]), pairs[1][1]
        self.assertIsNone(stable(pairs))

    def test_rotated_map_transform(self):
        np.testing.assert_allclose(to_map((1, 2, pi/2), (1.5, -2)), (3, 3.5))

    def test_rear_target_is_provisional(self):
        frames = [(scan([(-2, 0, 0.29732)], seed=i), scan(low=True)) for i in range(5)]
        self.assertEqual(stable(frames)[1], 0)
