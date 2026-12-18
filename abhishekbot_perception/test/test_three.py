"""Check bay packing, motion timeouts and the combined sensor path."""

import unittest
from math import cos, pi, sin
import numpy as np

from abhishekbot_perception.approach import to_map
from abhishekbot_perception.bay import Opening
from abhishekbot_perception.blue_delivery import shared_goals, clear_drop, inside
from abhishekbot_perception.blue_pick import REACH
from abhishekbot_perception.pick_place import (GRASP_REACH, GREEN_DEPTH, body_clear,
                                               green_drop_ok, green_step, inside_bay,
                                               rear_goals)
from abhishekbot_perception.search import SimDeadline
from abhishekbot_perception.small_objects import candidates
from abhishekbot_perception.pick_place import GREEN_SIDE, GREEN_STAGE, at_green_stage, stage_turn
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

    # The saved map gives a 0.95 m wide, 1.30 m deep bay. Red's slot is rear left.
    BAY = Opening(0., 0., 0., .95, 1.30)
    RED = [(1.0, .16)]

    def scans(self, pose, extra=(), wall=1.30):
        """Both scans with the held cylinder, red and any extra circles, robot frame."""
        c, s = cos(pose[2]), sin(pose[2])
        circles = [(.224, 0., .10)] + [
            ((x-pose[0])*c+(y-pose[1])*s, (y-pose[1])*c-(x-pose[0])*s, r)
            for x, y, r in [(*self.RED[0], .10), *extra]]
        return [scan(circles, low=low, wall=wall-pose[0]) for low in (False, True)]

    def test_green_drives_past_red_to_its_slot(self):
        """The old -0.16 lane left about 1 cm beside red. The new lane never stops there."""
        for depth in (-.68, -.2, .2, .45, .6):
            pose = (depth, GREEN_SIDE, 0.)
            self.assertTrue(body_clear(pose, self.RED))
            step = green_step(self.BAY, pose, *self.scans(pose), self.RED)
            self.assertEqual(step[0], 'go', (depth, step))
            self.assertLessEqual(step[1], .22)
            self.assertAlmostEqual(step[2], 0.)
        pose = (GREEN_DEPTH-GRASP_REACH['cylinder'], GREEN_SIDE, 0.)
        self.assertEqual(green_step(self.BAY, pose, *self.scans(pose), self.RED)[0], 'stop')
        self.assertTrue(green_drop_ok(self.BAY, pose, self.RED))
        self.assertFalse(body_clear((.6, -.16+.12, 0.), self.RED))

    def test_red_drives_straight_in_and_stops_at_its_slot(self):
        """Red is seen only by the low scan. It drives in without Nav2 and stops at 1.0 m."""
        for depth in (GREEN_STAGE, -.3, .3, .6):
            pose = (depth, .16, 0.)
            scans = [scan(wall=1.30-depth),
                     scan([(GRASP_REACH['small_sphere'], 0., .08)], low=True, wall=1.30-depth)]
            step = green_step(self.BAY, pose, *scans, [], 'small_sphere')
            self.assertEqual(step[0], 'go', (depth, step))
        pose = (1.0-GRASP_REACH['small_sphere'], .16, 0.)
        scans = [scan(wall=.5), scan([(GRASP_REACH['small_sphere'], 0., .08)], low=True, wall=.5)]
        self.assertEqual(green_step(self.BAY, pose, *scans, [], 'small_sphere')[0], 'stop')
        self.assertTrue(green_drop_ok(self.BAY, pose, [], 'small_sphere'))
        self.assertTrue(green_drop_ok(self.BAY, (.4, .16, 0.), [], 'small_sphere'))

    def test_blue_still_fits_after_green(self):
        green = to_map((GREEN_DEPTH-GRASP_REACH['cylinder'], GREEN_SIDE, 0.),
                       (GRASP_REACH['cylinder'], 0.))
        goals = shared_goals(self.BAY, [*self.RED, green])
        centre = to_map(goals[-1], (REACH, 0.))
        self.assertTrue(inside(self.BAY, centre))
        self.assertLessEqual(abs(centre[1]), .12)
        self.assertTrue(clear_drop(centre, [*self.RED, green]))

    def test_obstacle_stops_instead_of_failing(self):
        """A blocked lane stops the base. The caller then drops if green is inside."""
        pose = (.40, GREEN_SIDE, 0.)
        blocked = self.scans(pose, [(.40+.39, GREEN_SIDE+.15, .03)])
        step = green_step(self.BAY, pose, *blocked, self.RED)
        self.assertEqual(step[0], 'stop')
        self.assertTrue(green_drop_ok(self.BAY, pose, self.RED))
        # Not yet across the strip: the caller keeps the cylinder.
        self.assertFalse(green_drop_ok(self.BAY, (-.12, GREEN_SIDE, 0.), self.RED))
        # Never on top of red.
        self.assertFalse(green_drop_ok(self.BAY, (.70, .16, 0.), self.RED))

    def test_missing_arc_waits_and_bad_heading_holds(self):
        pose = (.2, GREEN_SIDE, 0.)
        empty = [scan(wall=1.1), scan(low=True, wall=1.1)]
        self.assertEqual(green_step(self.BAY, pose, *empty, self.RED)[0], 'wait')
        steep = (.2, GREEN_SIDE, .5)
        self.assertEqual(green_step(self.BAY, steep, *self.scans(steep), self.RED)[0], 'stop')
        with self.assertRaises(RuntimeError):
            green_step(self.BAY, (-1.5, GREEN_SIDE, 0.), *self.scans(pose), self.RED)
        tilted = (.3, GREEN_SIDE, -.25)
        self.assertEqual(green_step(self.BAY, tilted, *self.scans(tilted), self.RED)[0], 'stop')

    def test_turn_from_either_side_and_wrap(self):
        scans = [scan([(.224, 0., .10)], low=low, wall=.65) for low in (False, True)]
        for yaw in (0., 2.9, -2.9):
            bay = Opening(.7, -.12, yaw, .95, 1.30)
            x, y = to_map((bay.x, bay.y, yaw), (GREEN_STAGE+.05, GREEN_SIDE+.04))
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
        # A real obstacle beside the robot skips the turn instead of ending the run.
        self.assertIsNone(
            stage_turn(bay, (x, y, yaw+1), scan([(.224, 0., .1), (-.32, 0., .04)]), scans[1]))

    def test_lifted_red_and_fingers_are_not_obstacles(self):
        """Lifted 1.5 cm, red cuts a 6.6 cm arc. The fingers sit beside it."""
        bay = Opening(0., 0., 0., .95, 1.30)
        held = [(GRASP_REACH['small_sphere'], 0., .066),
                (GRASP_REACH['small_sphere'], .115, .012),
                (GRASP_REACH['small_sphere'], -.115, .012)]
        pose = (GREEN_STAGE, .16, .6)
        scans = [scan(wall=2.), scan(held, low=True, wall=2.)]
        w = stage_turn(bay, pose, *scans, 'small_sphere')
        self.assertIsNotNone(w)
        self.assertLess(w, 0.)
        pose = (.2, .16, 0.)
        scans = [scan(wall=1.1), scan(held, low=True, wall=1.1)]
        self.assertEqual(green_step(bay, pose, *scans, [], 'small_sphere')[0], 'go')

    def test_small_bay_stops(self):
        with self.assertRaises(RuntimeError):
            rear_goals(Opening(0., 0., 0., .85, 1.1), 'small_sphere')

    def test_slow_simulation_and_pause(self):
        clock = SimDeadline(0, 45., 0.)
        for wall in range(1, 601):
            self.assertFalse(clock.expired(wall*20000000, wall))
        self.assertFalse(clock.expired(12000000000, 646.))
        self.assertTrue(clock.expired(12000000000, 841.))

    def test_reset_and_timeout(self):
        self.assertTrue(SimDeadline(100, 45, 0).expired(0, 1))
        self.assertTrue(SimDeadline(0, 45, 0).expired(45000000000, 44))

    def test_second_object_at_rear(self):
        high = scan([(1.57, 0., .1)])
        low = scan([(1.57, .32, .08), (1.57, 0., .1)], low=True)
        hits = list(candidates(high, low, 'cylinder'))
        self.assertEqual(len(hits), 1)
        self.assertLess(np.linalg.norm(hits[0]-[1.57, 0]), .01)
