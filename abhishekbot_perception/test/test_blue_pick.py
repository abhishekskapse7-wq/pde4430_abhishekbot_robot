"""Synthetic scans of stationary targets for the blue-only fork trial."""

import unittest

from test_sphere import scan
from abhishekbot_perception.large_sphere import section_radius
from abhishekbot_perception.blue_pick import estimate_gap, target


def pair(rise=0., seed=1, lateral=0.):
    """Cast both scan planes through a sphere lifted by a known amount."""
    return (scan([(.52, lateral, section_radius(.26-rise))], seed=seed),
            scan([(.52, lateral, section_radius(.04-rise))], low=True, seed=seed+1))


class BlueTest(unittest.TestCase):
    """Check the height estimate, obstruction handling and false positives."""

    def test_rise(self):
        for seed in range(20):
            before = estimate_gap(*pair(seed=seed))
            after = estimate_gap(*pair(.008, seed))
            self.assertAlmostEqual(after-before, .008, delta=.002)
            self.assertLess(abs(before), .002)

    def test_off_centre(self):
        self.assertIsNone(estimate_gap(*pair(lateral=.05)))

    def test_dock(self):
        self.assertIsNotNone(target(*pair()))
        self.assertIsNone(target(pair()[0], scan(low=True)))

    def test_blocked(self):
        high, low = pair()
        low.ranges[65:70] = .22
        with self.assertRaises(RuntimeError):
            target(high, low)
