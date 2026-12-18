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
    return (all(abs(q.get(j, 0.)-.114) < .007 for j in RAILS)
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


def clear_rear(scan, half=.28):
    """Require usable coverage and no close return across the rear sweep."""
    cloud = points(scan, MAIN_X)
    angles = scan.angle_min + np.arange(len(scan.ranges))*scan.angle_increment
    rear = np.cos(angles) < -.35
    if np.count_nonzero(rear) < 30 or np.isfinite(cloud[rear, 0]).mean() < .85:
        return False
    return not np.any((cloud[:, 0] < -.095) & (cloud[:, 0] > -.60)
                      & (abs(cloud[:, 1]) < half))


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

    def back_off(self, distance, check, ticks, velocity):
        """Reverse only while the rear scan confirms clearance."""
        start = self.nav.odom.pose.pose.position
        try:
            for _ in ticks(6.+distance/.05, still=False):
                check()
                here = self.nav.odom.pose.pose.position
                if hypot(here.x-start.x, here.y-start.y) >= distance:
                    return
                if not clear_rear(self.nav.upper):
                    raise RuntimeError('Rear blocked before blue alignment. Holding sphere.')
                velocity(-.07, 0.)
            raise RuntimeError('Blue reverse timed out. Holding sphere.')
        finally:
            velocity()

    def drive_in(self, target, check, ticks, velocity, bay):
        """Drive straight to the drop pose on the raw scans, never through Nav2."""
        nav = self.nav
        nav.info('BLUE BAY ENTRY. Lining up on the lane, then driving straight in.')

        def frame():
            """Distance still to drive, sideways offset from the lane, heading error."""
            x, y, a = self.pose()
            dx, dy = target[0]-x, target[1]-y
            return (dx*cos(target[2])+dy*sin(target[2]),
                    dy*cos(target[2])-dx*sin(target[2]), wrap(a-target[2]), (x, y, a))

        def odom_yaw():
            q = nav.odom.pose.pose.orientation
            return atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

        def turn_to(yaw):
            """Turn by the map error, counted on the wheel odometry, which never lags."""
            # The map pose from AMCL arrives late in the slow simulation, which made the
            # turn overshoot. Fix the required change once, then track it on odometry.
            goal = odom_yaw()+wrap(yaw-self.pose()[2])
            try:
                for _ in ticks(40., still=False):
                    check()
                    error = wrap(goal-odom_yaw())
                    if abs(error) < .04:
                        break
                    velocity(0., float(np.copysign(np.clip(.6*abs(error), .05, .20), error)))
                else:
                    raise RuntimeError('Blue turn timed out. Holding sphere.')
            finally:
                velocity()
            for _ in ticks(1., still=False):
                velocity()

        def go_to(point):
            try:
                for _ in ticks(60., still=False):
                    check()
                    x, y, a = self.pose()
                    dx, dy = point[0]-x, point[1]-y
                    along = dx*cos(a)+dy*sin(a)
                    if along < .02:
                        if hypot(dx, dy) > .06:
                            raise RuntimeError('Missed blue alignment point. Holding sphere.')
                        return
                    velocity(float(np.clip(.6*along, .04, .10)),
                             float(np.clip(1.5*wrap(atan2(dy, dx)-a), -.2, .2)))
                raise RuntimeError('Blue line-up timed out. Holding sphere.')
            finally:
                velocity()

        ahead, lateral, heading, _ = frame()
        if abs(lateral) > .04:
            # 0.6 m sphere, 0.95 m bay: line up well outside before entering.
            if ahead < 1.15:
                nav.info(f'BLUE {lateral*100:.0f} cm off the lane. Backing out to line up.')
                self.back_off(min(.70, 1.25-ahead), check, ticks, velocity)
            ahead, lateral, heading, (x, y, a) = frame()
            point = (target[0]-.95*cos(target[2]), target[1]-.95*sin(target[2]))
            nav.info(f'BLUE LINE UP: {lateral*100:.0f} cm off the lane, {ahead:.2f} m out.')
            turn_to(atan2(point[1]-y, point[0]-x))
            go_to(point)
        turn_to(target[2])
        best, changed = None, 0.
        try:
            for t in ticks(90., still=False):
                check()
                x, y, a = self.pose()
                dx, dy = target[0]-x, target[1]-y
                ahead = dx*cos(target[2])+dy*sin(target[2])
                lateral = dy*cos(target[2])-dx*sin(target[2])
                heading = wrap(a-target[2])
                centre = to_map((x, y, a), (REACH, 0.))
                if (inside(bay, centre) and bay_frame(bay, centre)[0] >= .415
                        and clear_drop(centre, self.placed)):
                    nav.info('Blue inside bay with clearance. Stopping to verify.')
                    return
                if ahead <= .01:
                    nav.info('BLUE BAY ENTRY reached the drop pose.')
                    return
                if best is None or ahead < best-.01:
                    best, changed = ahead, t
                if t-changed > 8.:
                    nav.info(f'BLUE BAY ENTRY stopped making progress {ahead:.2f} m short.')
                    return
                hit = None
                for scan, offset in ((nav.upper, MAIN_X), (nav.lower, LOW_X)):
                    cloud = points(scan, offset)
                    # Check the sphere and its braking distance on both raw scans.
                    own = sphere_returns(scan, offset)
                    stamp = scan.header.stamp
                    age = nav.now() - (stamp.sec*10**9 + stamp.nanosec)
                    if not -1e8 <= age <= 2.5e8 or np.count_nonzero(own) < 8:
                        raise RuntimeError("Blue scan or load unconfirmed. Stopping.")
                    dx = cloud[:, 0]-REACH
                    gap = np.hypot(dx-np.clip(dx, 0., .06), cloud[:, 1])
                    near = (gap < .35) & ~own
                    if np.any(near):
                        hit = cloud[near][np.argmin(cloud[near][:, 0])]
                if hit is not None:
                    nav.info(f'BLUE BAY ENTRY: return at x={hit[0]:.2f}, y={hit[1]:.2f} m '
                             f'in front of the sphere. Stopping {ahead:.2f} m short.')
                    return
                # The sphere hides the floor ahead from both scanners, so also keep the
                # sphere clear of red and green as measured after their release.
                ball = to_map((x, y, a), (REACH+.04, 0.))
                if any(hypot(ball[0]-px, ball[1]-py) < .42 for px, py in self.placed):
                    nav.info(f'BLUE BAY ENTRY: next to an earlier load. Stopping {ahead:.2f} m '
                             'short.')
                    return
                want = float(np.clip(np.arctan2(lateral, .5), -.25, .25))
                velocity(float(np.clip(.6*ahead, .04, .12)),
                         float(np.clip(1.5*(want-heading), -.15, .15)))
        finally:
            velocity()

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

        def settle():
            """Hold zero velocity until the base has stopped, before any still-only check."""
            for _ in ticks(1.5, still=False):
                velocity()
                moving_check()

        def moving_check():
            """Checks that are valid while driving: fresh inputs and loaded forks."""
            if not nav.ready() or not fork_loaded(joints()):
                raise RuntimeError('Lost navigation or fork feedback. Stopping.')

        def wait(label, carrying, handover=None):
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
                if handover is not None:
                    px, py, a = self.pose()
                    if (hypot(px-handover[0], py-handover[1]) < .35
                            and abs(wrap(a-handover[2])) < .45):
                        # Close enough. Nav2 circles the exact pose with the loaded outline.
                        nav.cancelTask()
                        nav.moving_to_view = False
                        nav.info(f'{label}: near the staging pose. Handing over to the bay entry.')
                        for _ in ticks(.65, still=False):
                            velocity()
                        return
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
        centre = to_map(self.pose(), (REACH, 0.))
        depth, side = bay_frame(bay, centre)
        already = inside(bay, centre)
        nav.info(f'Blue centre now {depth:.2f} m in, {side:+.2f} m from the middle.')
        px, py, _ = self.pose()
        # Near the bay, Nav2 refuses to move the loaded outline. Line up without it.
        near = hypot(px-goals[0][0], py-goals[0][1]) < 1.6
        if already:
            nav.info('Blue is already inside the bay. Lowering it here.')
        elif near:
            nav.info('Blue is near the bay. Lining up without Nav2.')
        elif bay_frame(bay, self.pose())[0] > -1.30:
            # Close to the bay, the loaded outline can overlap a wall end and Nav2 will
            # not move. Back straight away first, checking the rear scan.
            nav.info('Close to the bay with blue. Backing 0.5 m away before the carry.')
            self.back_off(.50, moving_check, ticks, velocity)
            settle()
        # Nav2 only carries blue to the outside staging pose. Its last-metre entry stalled
        # with 'collision ahead' because the loaded outline nearly fills the opening.
        for goal, speed, label in zip(goals[:0 if already or near else 1], (.50,),
                                      ('BLUE CARRY',)):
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
            try:
                wait(label, True, goal)
            except RuntimeError as exc:
                if nav.moving_to_view:
                    nav.cancelTask()
                    nav.moving_to_view = False
                    velocity()
                    raise
                px, py, a = self.pose()
                if hypot(px-x, py-y) > 1.6:
                    raise
                nav.cancelTask()
                nav.info(f'{exc} Near the bay. Lining up without Nav2 from here.')
            px, py, a = self.pose()
            # The line-up corrects any offset or heading within 1.6 m of the staging pose.
            if hypot(px-x, py-y) > 1.6:
                raise RuntimeError('Blue carry ended far from the bay. Holding sphere.')
        if not already:
            check()
            self.drive_in(goals[-1], moving_check, ticks, velocity, bay)
            settle()
        check()
        centre = to_map(self.pose(), (REACH, 0.))
        depth, side = bay_frame(bay, centre)
        # Release once the whole 0.60 m sphere is past the strip and between the walls.
        pose = self.pose()
        d0, s0 = bay_frame(bay, pose)
        a = wrap(pose[2]-bay.yaw)
        x, y = points(nav.upper, MAIN_X).T
        along = d0+x*cos(a)-y*sin(a)
        across = s0+x*sin(a)+y*cos(a)
        for sign in (-1, 1):
            wall = ((abs(across-sign*bay.width/2) < .09)
                    & (along > -.18) & (along < .80)
                    & ~sphere_returns(nav.upper, MAIN_X))
            u, v = along[wall], across[wall]
            if u.size < 7 or np.ptp(u) < .18:
                raise RuntimeError('Blue: cannot see both bay walls. Holding sphere.')
            tip, gap = u.min(), sign*(np.median(v)-side)
            nav.info(f'BLUE LIDAR wall {sign}: depth {depth-tip:.3f}, gap {gap:.3f} m.')
            if abs(tip) > .085 or depth-tip < .36 or gap < .34:
                raise RuntimeError('Blue: live bay clearance unconfirmed. Holding sphere.')
        if not inside(bay, centre):
            raise RuntimeError(f'Sphere not fully inside: centre {depth:.2f} m in, '
                               f'{side:+.2f} m from the middle. Holding sphere.')
        nav.info(f'Blue centre {depth:.2f} m in, {side:+.2f} m from the middle.')
        if not clear_drop(centre, self.placed):
            raise RuntimeError('Blue too close to an earlier load. Holding sphere.')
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
        seen = None if match is None else bay_frame(bay, to_map(pose, match[0]))
        if (bay_frame(bay, pose)[0] > -.4 or match is None or match[1] < 3
                or not (seen[0] > .39 and abs(seen[1]) < bay.width/2-.31)):
            raise RuntimeError('Released. Could not verify final placement with both scans.')
        nav.info(f'Blue measured {seen[0]:.2f} m in, {seen[1]:+.2f} m from the middle.')
        nav.info('BLUE PLACEMENT OBSERVED. Use the independent course checker for the score.')
        return 0
