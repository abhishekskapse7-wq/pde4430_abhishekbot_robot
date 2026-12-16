"""Check bay packing, motion timeouts and the combined sensor path."""

import unittest
from math import pi
import numpy as np

from abhishekbot_perception.approach import to_map
from abhishekbot_perception.bay import Opening
from abhishekbot_perception.blue_delivery import shared_goals, clear_drop, inside
from abhishekbot_perception.blue_pick import REACH
from abhishekbot_perception.pick_place import (GRASP_REACH, can_set_down, entry_command, green_fits,
                                                inside_bay, rear_goals)
from abhishekbot_perception.search import SimDeadline
from abhishekbot_perception.small_objects import candidates
from abhishekbot_perception.pick_place import at_green_stage, stage_turn
from test_sphere import scan


class CombinedTest(unittest.TestCase):
    def test_separation_and_clearance(self):
        for angle in np.linspace(-pi, pi, 21):
            bay = Opening(-.43, .71, angle, .95, 1.30)
            earlier = []
            for kind in ('small_sphere', 'cylinder'):
                stage, goal = rear_goals(bay, kind)
                centre = to_map(goal, (GRASP_REACH[kind], 0.))
                self.assertFalse(inside_bay(bay, stage))
                self.assertTrue(inside_bay(bay, centre))
                earlier.append(centre)
            self.assertGreater(np.linalg.norm(np.subtract(*earlier)), .30)
            drop = shared_goals(bay, earlier)[-1]
            for delta in (-.055, 0., .055):
                centre = to_map(drop, (REACH+delta, 0.))
                self.assertTrue(inside(bay, centre))
                self.assertTrue(clear_drop(centre, earlier))
                self.assertFalse(clear_drop(centre, earlier+[centre]))

    def test_early_green_release(self):
        for angle in np.linspace(-pi, pi, 21):
            bay = Opening(-.43, .71, angle, .95, 1.30)
            frame = (bay.x, bay.y, bay.yaw)
            red = to_map(frame, (.96, .16))
            green = to_map(frame, (.80, -.16))
            self.assertTrue(green_fits(bay, green, [red]))
            final = shared_goals(bay, [red, green])[-1]
            centre = to_map(final, (REACH, 0.))
            self.assertTrue(clear_drop(centre, [red, green]))
            self.assertTrue(inside(bay, centre))

    def test_no_space_for_blue(self):
        bay = Opening(0., 0., 0., .95, 1.30)
        for point in ((.66, -.16), (.8, .16), (.8, -.03), (.76, -.10)):
            self.assertFalse(green_fits(bay, point))
        with self.assertRaises(RuntimeError):
            shared_goals(bay, [(.7, 0.), (.94, .15)])

    def test_green_straight_entry(self):
        bay = Opening(0., 0., 0., .95, 1.30)
        red = [(.96, .16)]
        scans = [scan([(.224, 0., .10)], low=low, wall=.63) for low in (False, True)]
        for depth in (-.68, .25, .48, .55):
            v, w = entry_command(bay, (depth, -.16, 0.), *scans, red)
            self.assertGreater(v, 0.)
            self.assertLessEqual(v, .22)
            self.assertAlmostEqual(w, 0.)
        self.assertEqual(entry_command(bay, (.58, -.16, 0.), *scans, red), (0., 0.))
        for pose in ((.2, -.32, 0.), (.3, -.17, .5)):
            with self.assertRaises(RuntimeError):
                entry_command(bay, pose, *scans, red)
        for upper in (scan(), scan([(.224, 0., .1), (.20, .18, .045)])):
            with self.assertRaises(RuntimeError):
                entry_command(bay, (.40, -.16, 0.), upper, scans[1], red)

    def test_blocked_but_already_across_strip(self):
        bay = Opening(0., 0., 0., .95, 1.30)
        red = [(.96, .16)]
        self.assertTrue(can_set_down(bay, (.58, -.16, 0.), red))
        self.assertFalse(can_set_down(bay, (.48, -.16, 0.), red))
        self.assertFalse(can_set_down(bay, (.58, .0, 0.), red))
        self.assertFalse(can_set_down(bay, (-.12, -.16, 0.), red))
        self.assertFalse(can_set_down(bay, (.48, -.32, 0.), red))
        self.assertFalse(can_set_down(bay, (.70, .13, 0.), red))
        self.assertFalse(can_set_down(bay, (.90, -.16, 0.), red))

    def test_turn_from_either_side_and_wrap(self):
        scans = [scan([(.224, 0., .10)], low=low, wall=.65) for low in (False, True)]
        for yaw in (0., 2.9, -2.9):
            bay = Opening(.7, -.12, yaw, .95, 1.30)
            x, y = to_map((bay.x, bay.y, yaw), (-.63, -.16))
            for start in np.linspace(-pi, pi, 17):
                a = yaw+start
                self.assertTrue(at_green_stage(bay, (x, y, a)))
                for _ in range(140):
                    w = stage_turn(bay, (x, y, a), *scans)
                    self.assertLessEqual(abs(w), .38)
                    if not w:
                        break
                    a += .1*w
                self.assertEqual(w, 0.)
        with self.assertRaises(RuntimeError):
            stage_turn(bay, (x, y, yaw+1), scan([(.224, 0., .1), (-.32, 0., .04)]), scans[1])

    def test_small_bay_stops(self):
        with self.assertRaises(RuntimeError):
            rear_goals(Opening(0., 0., 0., .85, 1.1), 'small_sphere')

    def test_slow_simulation_and_pause(self):
        clock = SimDeadline(0, 45., 0.)
        for wall in range(1, 601):
            self.assertFalse(clock.expired(wall*20000000, wall))
        self.assertTrue(clock.expired(12000000000, 646.))

    def test_reset_and_timeout(self):
        self.assertTrue(SimDeadline(100, 45, 0).expired(0, 1))
        self.assertTrue(SimDeadline(0, 45, 0).expired(45000000000, 44))

    def test_second_object_at_rear(self):
        high = scan([(1.57, 0., .1)])
        low = scan([(1.57, .32, .08), (1.57, 0., .1)], low=True)
        hits = list(candidates(high, low, 'cylinder'))
        self.assertEqual(len(hits), 1)
        self.assertLess(np.linalg.norm(hits[0]-[1.57, 0]), .01)
