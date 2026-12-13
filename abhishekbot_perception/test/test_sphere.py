"""Synthetic ray intersections for the two AbhishekBot scan planes."""

from types import SimpleNamespace
import unittest

import numpy as np

from abhishekbot_perception.large_sphere import find_candidates, low_agrees


def scan(circles=(), low=False, wall=None, seed=5):
    offset, span, count, limit = ((0.083, np.pi / 3, 240, 3) if low
                                  else (-0.095, np.pi, 720, 12))
    a = np.linspace(-span, span, count)
    rays = np.column_stack((np.cos(a), np.sin(a)))
    r = np.full(count, np.inf)
    if wall is not None:
        r = np.where(rays[:, 0] > 0, (wall - offset) / rays[:, 0], np.inf)
    for x, y, radius in circles:
        v = np.array([x - offset, y])
        projection = rays @ v
        disc = radius**2 - (v @ v - projection**2)
        hit = projection - np.sqrt(np.maximum(0, disc))
        r = np.minimum(r, np.where((disc >= 0) & (hit > 0), hit, np.inf))
    r += np.random.default_rng(seed).normal(0, 0.002, count)
    return SimpleNamespace(angle_min=-span, angle_increment=a[1] - a[0],
                           ranges=r, range_min=0.025 if low else 0.08, range_max=limit)


class TestSphere(unittest.TestCase):
    def test_two_heights(self):
        for seed in range(20):
            hits = find_candidates(scan([(1.8, -0.4, 0.29732)], wall=3, seed=seed))
            self.assertEqual(len(hits), 1)
            np.testing.assert_allclose(hits[0], [1.8, -0.4], atol=0.02)
            self.assertTrue(low_agrees(scan([(1.8, -0.4, 0.14967)], True), hits[0]))
            self.assertFalse(low_agrees(scan([(1.8, -0.4, 0.25)], True), hits[0]))

    def test_main_only(self):
        hit, = find_candidates(scan([(3.8, 0.3, 0.29732)]))
        np.testing.assert_allclose(hit, [3.8, 0.3], atol=0.02)
        self.assertFalse(low_agrees(scan([(3.8, 0.3, 0.14967)], True), hit))

    def test_rear_seam(self):
        hit, = find_candidates(scan([(-2, 0, 0.29732)]))
        np.testing.assert_allclose(hit, [-2, 0], atol=0.02)

    def test_wall_and_arena_pillars(self):
        for radius in (0.1, 0.15, 0.2, 0.25):
            self.assertEqual(find_candidates(scan([(1.4, 0.1, radius)], wall=3)), [])
        self.assertEqual(find_candidates(scan(wall=2)), [])

    def test_occlusion_and_bad_ranges(self):
        msg = scan([(1, 0, 0.25), (2, 0, 0.29732)])
        msg.ranges[0:3] = [np.nan, -1, 22]
        self.assertEqual(find_candidates(msg), [])

    def test_ambiguous_scene(self):
        self.assertEqual(len(find_candidates(scan([
            (2, 1, 0.29732), (2, -1, 0.29732)]))), 2)
