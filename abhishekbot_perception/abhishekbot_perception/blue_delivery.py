"""Carry the large sphere to a detected opening and verify it after backing out."""

from math import atan2, cos, hypot, sin
from time import monotonic

import numpy as np

from .approach import to_map
from .bay import find_bays
from .blue_pick import FINGERS, LIFT, RAILS, REACH, estimate_gap
from .large_sphere import LOW_X, MAIN_X, points
from .pick_place import bay_frame, set_cruise, wrap
from .search import SimDeadline


def fork_loaded(q):
    """Require the deployed slides, both supports and measured lift travel."""
    return (all(abs(q.get(j, 0.)-.114) < .005 for j in RAILS)
            and all(.044 < q.get(j, 0.) < .063 for j in FINGERS)
            and .005 < q.get(LIFT, 0.) < .017)


def sphere_returns(scan, offset):
    """Select only hits near the expected circular surface of the lifted load."""
    r = np.linalg.norm(points(scan, offset)-[REACH, 0.], axis=1)
    if offset == MAIN_X:
        return abs(r-.296) < .029
    if offset == LOW_X:
        return abs(r-.134) < .031
    raise ValueError('Unknown scanner')


def bay_goals(bay, shared=False):
    """Derive an outside alignment pose and a shallow drop from the detected walls."""
    if bay.width < .86 or bay.depth < 1.02:
        raise RuntimeError('Insufficient bay clearance for blue.')
    return [(float(bay.x+d*cos(bay.yaw)), float(bay.y+d*sin(bay.yaw)), float(bay.yaw))
            for d in (-1.04, -.045 if shared else .055)]


def clear_drop(centre, placed):
    """Keep 40 cm combined radii plus 4 cm from earlier scan observations."""
    return all(hypot(centre[0]-x, centre[1]-y) > .44 for x, y in placed)


def shared_goals(bay, placed):
    """Fit the blue load between the observed releases and the entrance strip."""
    bay_goals(bay, True)
    for depth in (.46, .445, .435, .425, .415):
        for side in (0., .03, .06, .09, .11, .12, -.03, -.06, -.09, -.11, -.12):
            if abs(side)+.35 > bay.width/2:
                continue
            centre = to_map((bay.x, bay.y, bay.yaw), (depth, side))
            if (inside(bay, centre)
                    and all(hypot(centre[0]-x, centre[1]-y) > (.445 if depth < .435 else .452)
                            for x, y in placed)
                    and (depth <= .435 or clear_drop(to_map((bay.x, bay.y, bay.yaw),
                                                            (depth+.055, side)), placed))):
                return [(*to_map((bay.x, bay.y, bay.yaw), (d, side)), float(bay.yaw))
                        for d in (-1.04, depth-REACH)]
    raise RuntimeError('No clear blue slot between the measured loads and the strip.')


def inside(bay, centre):
    """Allow for the sphere radius, half the yellow strip and map uncertainty."""
    depth, lateral = bay_frame(bay, centre)
    return .39 < depth < bay.depth-.46 and abs(lateral) < bay.width/2-.34


def footprint(loaded):
    """Enclose the 0.60 m sphere, extended forks and chassis in base coordinates."""
    if loaded:
        return [(-.25, -.21), (.22, -.31), (.60, -.34), (.77, -.25),
                (.85, -.13), (.85, .13), (.77, .25), (.60, .34),
                (.22, .31), (-.25, .21)]
    return [(-.25, -.21), (.33, -.21), (.33, .21), (-.25, .21)]


def outline_size(msg):
    """Use polygon diameter so the check is independent of rotation and map origin."""
    pts = msg.polygon.points
    return max((hypot(a.x-b.x, a.y-b.y) for a in pts for b in pts), default=0.)


def clear_rear(scan):
    """Require usable coverage and no close return across the rear sweep."""
    cloud = points(scan, MAIN_X)
    angles = scan.angle_min + np.arange(len(scan.ranges))*scan.angle_increment
    rear = np.cos(angles) < -.35
    if np.count_nonzero(rear) < 30 or np.isfinite(cloud[rear, 0]).mean() < .85:
        return False
    return not np.any((cloud[:, 0] < -.095) & (cloud[:, 0] > -.60)
                      & (abs(cloud[:, 1]) < .28))


class Delivery:
    """Use the existing Nav2 client, raw scans and measured actuator states."""

    def __init__(self, nav, placed=()):
        self.placed = tuple(placed)
        from geometry_msgs.msg import Polygon, PolygonStamped
        from nav_msgs.msg import OccupancyGrid
        from rclpy.parameter_client import AsyncParameterClient
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        self.nav = nav
        self.grid = None
        self.cruise = AsyncParameterClient(nav, '/controller_server')
        self.sub = nav.create_subscription(
            OccupancyGrid, '/map', lambda m: setattr(self, 'grid', m),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.sizes = {}
        self.outlines = [nav.create_subscription(
            PolygonStamped, '/' + name + '_costmap/published_footprint',
            lambda msg, key=name: self.sizes.update({key: outline_size(msg)}),
            qos_profile_sensor_data)
            for name in ('local', 'global')]
        self.pubs = [nav.create_publisher(Polygon, '/' + name + '_costmap/footprint', 1)
                     for name in ('local', 'global')]

    def pose(self):
        """Reject missing, old or future map transforms."""
        from rclpy.time import Time
        from tf2_py import TransformException
        try:
            t = self.nav.buffer.lookup_transform('map', 'base_footprint', Time())
        except TransformException as exc:
            raise RuntimeError('Missing robot pose in map.') from exc
        if abs(self.nav.now()-Time.from_msg(t.header.stamp).nanoseconds) > .7e9:
            raise RuntimeError('Stale map transform.')
        p, q = t.transform.translation, t.transform.rotation
        return p.x, p.y, atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

    def run(self, joints, measure, actuate, ticks, velocity):
        """Check the load, navigate in two stages, then set down and withdraw."""
        from geometry_msgs.msg import Point32, Polygon, PoseStamped
        from nav2_simple_commander.robot_navigator import TaskResult

        nav = self.nav
        if self.grid is None or self.grid.header.frame_id != 'map':
            raise RuntimeError('No saved map. Holding the load.')
        bays = find_bays(self.grid)
        if len(bays) != 1:
            raise RuntimeError('Expected one clear bay. Holding the load.')
        bay = bays[0]
        goals = shared_goals(bay, self.placed) if self.placed else bay_goals(bay)
        if self.placed and len(self.placed) != 2:
            raise RuntimeError('Expected two observed rear placements.')
        if not clear_drop(to_map(goals[-1], (REACH, 0.)), self.placed):
            raise RuntimeError('Insufficient room in front of previous loads.')
        nav.info('BAY DETECTED. Checking the lifted blue sphere.')

        def shape(loaded):
            """Wait for both costmap subscribers before issuing motion."""
            polygon = Polygon(points=[Point32(x=x, y=y) for x, y in footprint(loaded)])
            if not all(p.get_subscription_count() for p in self.pubs):
                raise RuntimeError('Missing Nav2 footprint subscriber.')
            self.sizes.clear()
            for _ in ticks(1.35):
                for pub in self.pubs:
                    pub.publish(polygon)

            for _ in ticks(4.):
                if len(self.sizes) == 2 and all(
                        (v > 1.05 if loaded else .5 < v < .85) for v in self.sizes.values()):
                    return
                for pub in self.pubs:
                    pub.publish(polygon)
            raise RuntimeError(f'Footprint change unconfirmed: {self.sizes}')

        def check():
            if not nav.ready() or not fork_loaded(joints()):
                raise RuntimeError('Lost navigation or fork feedback. Stopping.')
            if not .002 < measure() < .019:
                raise RuntimeError('Blue load unconfirmed. Keeping the forks in place.')

        def wait(label, carrying):
            """Cancel an incomplete action on stale data or a sustained loss of load."""
            nav.moving_to_view = True
            start = last_good = nav.now()
            deadline = SimDeadline(start, 120. if carrying else 30., monotonic())
            last_check = start - 1e9
            report = monotonic()
            while not nav.isTaskComplete():
                now = nav.now()
                if not nav.ready() or deadline.expired(now, monotonic()):
                    raise RuntimeError(label+' timed out or lost fresh data.')
                if carrying:
                    if not fork_loaded(joints()):
                        raise RuntimeError('Lost fork position. Stopping the carry.')
                    if now-last_check >= 1e8:
                        last_check = now
                        gap = estimate_gap(nav.upper, nav.lower)
                        if gap is not None and .0015 < gap < .020:
                            last_good = now
                        if now-last_good > .65e9:
                            raise RuntimeError('Cannot confirm the ball on the forks. Stopping.')
                if monotonic() >= report:
                    fb = nav.getFeedback()
                    remaining = getattr(fb, 'distance_remaining', None)
                    if remaining is not None:
                        nav.info(f'{label}: {remaining:.2f} m remaining.')
                    report = monotonic()+10.
            nav.moving_to_view = False
            if nav.getResult() != TaskResult.SUCCEEDED:
                raise RuntimeError(label+' did not reach the requested pose.')
            for _ in ticks(.65, still=False):
                pass

        shape(True)
        for goal, speed, label in zip(goals, (.50, .22), ('BLUE CARRY', 'BLUE BAY ENTRY')):
            check()
            set_cruise(nav, self.cruise, speed)
            x, y, angle = goal
            msg = PoseStamped()
            msg.header.frame_id = 'map'
            msg.header.stamp = nav.get_clock().now().to_msg()
            msg.pose.position.x, msg.pose.position.y = x, y
            msg.pose.orientation.z, msg.pose.orientation.w = sin(angle/2), cos(angle/2)
            nav.info(label)
            if not nav.goToPose(msg):
                raise RuntimeError(label+' was rejected.')
            wait(label, True)
            px, py, a = self.pose()
            if hypot(px-x, py-y) > .15 or abs(wrap(a-angle)) > .21:
                raise RuntimeError('Bay alignment outside tolerance. Holding sphere.')
        check()
        if not inside(bay, to_map(self.pose(), (REACH, 0.))):
            raise RuntimeError('Sphere centre lacks clearance. Holding sphere.')
        if not clear_drop(to_map(self.pose(), (REACH, 0.)), self.placed):
            raise RuntimeError('Too close to an earlier placement. Holding sphere.')
        nav.info('BLUE RELEASE. Lowering to the floor.')
        actuate('lower')
        if abs(measure()) > .004:
            raise RuntimeError('Floor contact unconfirmed. Supports stay closed.')
        actuate('open')
        actuate('retract')
        shape(False)
        # The rear of the released sphere sits inside a rectangular costmap
        # approximation of the open jaws. Withdraw straight until it clears.
        start = nav.odom.pose.pose.position
        try:
            for _ in ticks(6., still=False):
                current = nav.odom.pose.pose.position
                if hypot(current.x-start.x, current.y-start.y) >= .18:
                    break
                if not clear_rear(nav.upper):
                    raise RuntimeError('Rear scan obstructed after release.')
                velocity(-.07, 0.)
            else:
                raise RuntimeError('Initial withdrawal timed out.')
        finally:
            velocity()
        for _ in ticks(.55, still=False):
            pass
        depth, _ = bay_frame(bay, self.pose())
        retreat = float(depth+.64)
        if not .30 < retreat < .90 or not nav.backup_client.wait_for_server(timeout_sec=8.):
            raise RuntimeError('Cannot confirm retreat after release.')
        nav.info('BLUE RELEASED. Backing away to check the sphere.')
        if not nav.backup(backup_dist=retreat, backup_speed=.16, time_allowance=25):
            raise RuntimeError('Backup rejected.')
        wait('BLUE RETREAT', False)
        pose, match, _ = nav.observe()
        if (bay_frame(bay, pose)[0] > -.4 or match is None or match[1] < 3
                or not inside(bay, to_map(pose, match[0]))):
            raise RuntimeError('Released. Could not verify final placement with both scans.')
        nav.info('BLUE PLACEMENT OBSERVED. Use the independent course checker for the score.')
        return 0
