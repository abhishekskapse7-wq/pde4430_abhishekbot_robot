"""Pick one object or run the selected jaw and fork sequence."""

from collections import deque
from math import atan2, cos, hypot, pi, sin
from time import monotonic

import numpy as np

from .approach import to_map
from .bay import find_bays
from .large_sphere import LOW_X, MAIN_X, points
from .search import SimDeadline, choose_view
from .small_objects import candidates, clear_area, grip_ok


# Both slider housings reach 242 mm plus the measured lift. The scan is at 260 mm.
CARRY_HEIGHT = .015
GRASP_REACH = {'small_sphere': .210, 'cylinder': .224}
# Green's lane, right of the bay centreline. Red keeps +0.16. At -0.20 the 0.42 m body
# passes red with about 5 cm to spare and keeps about 6.5 cm from the right wall.
GREEN_SIDE = -.20
# Cylinder centre depth for green, which leaves blue a centred slot near the entrance.
GREEN_DEPTH = .86
# Base depth of green's staging pose, far enough out to correct the lane before the mouth.
GREEN_STAGE = -.80
# Rear, front (open jaws) and half width of the base_footprint outline.
BODY = (-.25, .33, .21)
# Lane side and target load-centre depth for each jaw load in the three-object run.
LANES = {'small_sphere': (.16, 1.0), 'cylinder': (GREEN_SIDE, GREEN_DEPTH)}
# Radius of the held load's arc in the upper and lower scans (None: not seen).
LOAD_ARCS = {'small_sphere': (None, .08), 'cylinder': (.10, .10)}


def own_returns(cloud, kind):
    """Mark returns from the held load and the closed jaws, never obstacles.

    A lifted sphere cuts a smaller arc than its 8 cm floor section, so match the
    whole load disc plus the fingers rather than one arc radius.
    """
    x, y = cloud[:, 0], cloud[:, 1]
    near_load = np.linalg.norm(cloud-[GRASP_REACH[kind], 0.], axis=1) < .14
    in_jaws = (x > 0.) & (x < GRASP_REACH[kind]+.12) & (abs(y) < .15)
    return near_load | in_jaws


def load_mask(cloud, kind, offset):
    """Mark returns from the held load. Return None if this scan cannot see it."""
    if LOAD_ARCS[kind][0 if offset == MAIN_X else 1] is None:
        return None
    return np.linalg.norm(cloud-[GRASP_REACH[kind], 0.], axis=1) < .14


def wrap(a):
    """Wrap an angle in radians to the range -pi to pi."""
    return atan2(sin(a), cos(a))


def delivery_goals(bay, deep=False):
    """Stage outside and drive straight in, accounting for the front grasp."""
    if bay.width < .70 or bay.depth < .85:
        raise RuntimeError('Bay lacks clearance.')
    if deep and bay.depth < 1.12:
        raise RuntimeError('Bay too shallow for two placements.')
    # Measured from the detected mouth. Leave room for the second grasp and
    # Nav2's 9 cm stopping tolerance. Only the first of two loads goes further.
    inside = .50 if deep else .125
    return [(bay.x+d*cos(bay.yaw), bay.y+d*sin(bay.yaw), bay.yaw)
            for d in (-.57, inside)]


def bay_frame(bay, point):
    """Depth into the bay and lateral displacement from its centreline."""
    dx, dy = point[0]-bay.x, point[1]-bay.y
    return dx*cos(bay.yaw)+dy*sin(bay.yaw), dy*cos(bay.yaw)-dx*sin(bay.yaw)


def inside_bay(bay, point):
    """Require the entire 20 cm object past the entrance, with a strip margin."""
    along, across = bay_frame(bay, point)
    return .19 < along < bay.depth-.19 and abs(across) < bay.width/2-.13


def set_cruise(nav, client, velocity):
    """Wait for Nav2 to acknowledge a change while the base is stopped."""
    import rclpy
    from rclpy.parameter import Parameter

    if not client.wait_for_services(timeout_sec=8.0):
        raise RuntimeError('Nav2 speed service unavailable. Staying stopped.')
    request = client.set_parameters([Parameter('FollowPath.desired_linear_vel', value=velocity)])
    rclpy.spin_until_future_complete(nav, request, timeout_sec=8.0)
    if not request.done() or request.cancelled() or request.exception() is not None:
        raise RuntimeError('Nav2 did not confirm the speed. Staying stopped.')
    results = request.result().results
    if not results or not results[0].successful:
        raise RuntimeError('Nav2 rejected the speed. Staying stopped.')
    nav.info(f'Nav2 cruise speed set to {velocity:.2f} m/s.')


def rear_goals(bay, kind):
    """Fit two rear slots relative to the sensed walls, leaving the entrance free."""
    if bay.width < .92 or bay.depth < 1.24:
        raise RuntimeError('Bay too small for three separate placements.')
    side = .16 if kind == 'small_sphere' else GREEN_SIDE
    depth = min(.87 if kind == 'cylinder' else 1., bay.depth-.29) - GRASP_REACH[kind]
    stage = GREEN_STAGE
    return [(float(bay.x+d*cos(bay.yaw)-side*sin(bay.yaw)),
             float(bay.y+d*sin(bay.yaw)+side*cos(bay.yaw)), float(bay.yaw))
            for d in (stage, depth)]


def green_drop_ok(bay, pose, placed=(), kind='cylinder'):
    """Accept any release with the whole load inside and clear of earlier loads."""
    centre = to_map(pose, (GRASP_REACH[kind], 0.))
    return (inside_bay(bay, centre)
            and all(hypot(centre[0]-x, centre[1]-y) > .23 for x, y in placed))


def body_clear(pose, placed, ahead=.04, margin=.025):
    """Check the body, extended by ahead, against the observed earlier loads."""
    c, s = cos(pose[2]), sin(pose[2])
    rear, front, half = BODY
    for x, y in placed:
        u = (x-pose[0])*c+(y-pose[1])*s
        v = (y-pose[1])*c-(x-pose[0])*s
        gap = hypot(max(rear-u, 0., u-front-ahead), max(abs(v)-half, 0.))
        if gap < .10+margin:
            return False
    return True


def green_step(bay, pose, upper, lower, placed, kind='cylinder'):
    """Return ('go', v, w), ('wait', reason) or ('stop', reason) for the straight entry.

    The robot stops instead of failing. The caller then lowers the cylinder wherever
    it is, provided the whole cylinder is already inside the bay.
    """
    lane, target = LANES[kind]
    depth, side = bay_frame(bay, pose)
    heading = wrap(pose[2]-bay.yaw)
    reach = depth+GRASP_REACH[kind]*cos(heading)
    if reach >= target:
        return 'stop', f'Target depth reached ({reach:.2f} m)'
    if not -1.20 < depth < .80:
        raise RuntimeError(f'Green lane misaligned: depth {depth:.3f}, side {side:.3f}, '
                           f'heading {heading:.3f}. Holding cylinder.')
    if abs(heading) > (.55 if depth+BODY[1] < -.10 else .30):
        return 'stop', f'Heading {heading:.2f} rad too steep for the mouth'
    # The side walls only matter once the jaws reach the mouth.
    if (depth+BODY[1] > -.05
            and abs(side)+BODY[2]+BODY[1]*abs(sin(heading)) > bay.width/2-.012):
        return 'stop', 'Close to a bay wall'
    if not body_clear(pose, placed):
        return 'stop', 'Next to an earlier load'
    for msg, offset in ((upper, MAIN_X), (lower, LOW_X)):
        cloud = points(msg, offset)
        load = load_mask(cloud, kind, offset)
        if load is not None and np.count_nonzero(load) < 5:
            return 'wait', 'Held load not visible in the scans'
        load = own_returns(cloud, kind)
        if np.any((cloud[:, 0] > 0.) & (cloud[:, 0] < BODY[1]+.08)
                  & (abs(cloud[:, 1]) < BODY[2]+.025) & ~load):
            return 'stop', 'Return close to the jaws or body'
    # Steer towards a point on the lane ahead. Correct firmly before the mouth,
    # then only trim inside the bay.
    outside = depth+BODY[1] < -.10
    error = lane-side
    want = np.clip(atan2(error, .20 if outside else .60), -.40, .40)
    limit = .35 if outside else .10
    steer = np.clip(2.0*(want-heading), -limit, limit)
    # Same top speed as the earlier bay entry. Slower only while fixing the lane.
    room = -(depth+BODY[1])
    v = ((.12 if room > .35 else .05) if outside and abs(error) > .025
         else .85*(target-reach))
    return 'go', float(np.clip(v, .05, .22)), float(steer)


def at_green_stage(bay, pose, kind='cylinder'):
    """Hand over position control before Nav2 starts its final yaw correction."""
    d, s = bay_frame(bay, pose)
    return abs(d-GREEN_STAGE) <= .15 and abs(s-LANES[kind][0]) <= .10


def can_turn_here(bay, pose):
    """Turn on the spot only where the 0.41 m swept circle stays outside the mouth."""
    return bay_frame(bay, pose)[0] < -.45


def lane_point(bay, kind, depth=-.50):
    """Map point on the load's lane, just outside the mouth, to line up from."""
    return to_map((bay.x, bay.y, bay.yaw), (depth, LANES[kind][0]))


def stage_turn(bay, pose, upper, lower, kind='cylinder', yaw=None):
    """Rotate only outside the bay, with a clear swept disc and bounded speed."""
    if not can_turn_here(bay, pose):
        return None
    error = wrap((bay.yaw if yaw is None else yaw)-pose[2])
    # The straight entry corrects up to 0.23 rad, so stop turning well before that.
    if abs(error) <= .09:
        return 0.
    for scan, offset in ((upper, MAIN_X), (lower, LOW_X)):
        cloud = points(scan, offset)
        load = load_mask(cloud, kind, offset)
        if load is not None and np.count_nonzero(load) < 5:
            raise RuntimeError('Cannot confirm the held load before turning.')
        if np.any((np.linalg.norm(cloud, axis=1) < .41) & ~own_returns(cloud, kind)):
            return None
    # A minimum rate keeps the turn moving near the target in the slow simulation.
    return float(np.copysign(np.clip(.95*abs(error), .14, .38), error))


def mission(nav):
    """Find, grasp and optionally deliver one object or the two-object sequence."""
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import OccupancyGrid
    from rclpy.parameter_client import AsyncParameterClient
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64
    from tf2_py import TransformException
    from nav2_simple_commander.robot_navigator import TaskResult

    kind = nav.declare_parameter('object_kind', 'small_sphere').value
    deliver = nav.declare_parameter('deliver', False).value
    # Match the launch default when the node is started with ros2 run.
    sequence = nav.declare_parameter('sequence', deliver and kind == 'small_sphere').value
    triple = nav.declare_parameter('all_three', False).value
    if triple and not sequence:
        raise RuntimeError('Three deliveries require the two-object sequence.')
    placed = []
    if sequence and (kind != 'small_sphere' or not deliver):
        raise RuntimeError('Sequence requires small_sphere and deliver:=true.')
    if kind not in ('small_sphere', 'cylinder'):
        raise RuntimeError('Choose small_sphere or cylinder.')
    nav.empty_map = nav.joints = None
    nav.create_subscription(OccupancyGrid, '/map', lambda m: setattr(nav, 'empty_map', m),
                            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    nav.create_subscription(JointState, '/joint_states', lambda m: setattr(nav, 'joints', m),
                            qos_profile_sensor_data)
    jaw = nav.create_publisher(Float64, '/gripper/position_cmd', 1)
    lift = nav.create_publisher(Float64, '/gripper/lift_cmd', 1)
    drive = nav.create_publisher(TwistStamped, '/cmd_vel', 1)
    entry = nav.create_publisher(TwistStamped, '/cmd_vel_nav', 1) if triple else None
    cruise = AsyncParameterClient(nav, '/controller_server')

    def stamp(m):
        """Return a message header stamp in nanoseconds."""
        return Time.from_msg(m.header.stamp).nanoseconds

    def feedback():
        """Return fresh left jaw, right jaw and lift positions in metres."""
        if nav.joints is None or not -1e8 <= nav.now()-stamp(nav.joints) <= 5e8:
            raise RuntimeError('No fresh /joint_states. Check joint_state_broadcaster.')
        pos = dict(zip(nav.joints.name, nav.joints.position))
        keys = ('left_finger_joint', 'right_finger_joint', 'gripper_lift_joint')
        if any(k not in pos for k in keys):
            raise RuntimeError('Missing gripper joints on /joint_states.')
        return np.array([pos[k] for k in keys])

    def base():
        """Return the robot pose (x, y, yaw) in the map frame from fresh TF."""
        try:
            t = nav.buffer.lookup_transform('map', 'base_footprint', Time())
        except TransformException as exc:
            raise RuntimeError(f'No map pose: {exc}') from exc
        if abs(nav.now()-stamp(t)) > .7e9:
            raise RuntimeError('Stale map pose.')
        p, q = t.transform.translation, t.transform.rotation
        return p.x, p.y, atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

    def ticks(seconds):
        """Use simulated seconds with a separate timeout for a stalled VM."""
        start = last = nav.now()
        deadline = SimDeadline(start, seconds+1., monotonic())
        while rclpy.ok() and not deadline.expired(nav.now(), monotonic()):
            rclpy.spin_once(nav, timeout_sec=.04)
            now = nav.now()
            if now < start:
                raise RuntimeError('Simulation clock reset.')
            if now-last < 4e7:
                continue
            if not nav.ready():
                raise RuntimeError('Stale scan, odometry, navigation or costmap.')
            last = now
            yield (now-start)*1e-9
            if now-start >= seconds*1e9:
                return
        raise RuntimeError('Simulation stalled.')

    def speed(v=0., w=0.):
        """Publish one stamped velocity command for fine positioning."""
        msg = TwistStamped()
        msg.header.stamp = nav.get_clock().now().to_msg()
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        drive.publish(msg)

    def actuate(pub, start, end, duration):
        """Ramp a gripper target over time and return the measured joints."""
        for t in ticks(duration+.4):
            pub.publish(Float64(data=float(start+(end-start)*min(1., t/duration))))
        return feedback()

    def identify():
        """Return the target centre if exactly one match appears in both scans."""
        if abs(stamp(nav.upper)-stamp(nav.lower)) > 130e6:
            return None
        pose = base()
        hits = [c for c in candidates(nav.upper, nav.lower, kind)
                if clear_area(nav.empty_map, to_map(pose, c), .16)]
        return hits[0] if len(hits) == 1 else None

    def stationary():
        """Return a target centre that stays steady over four still scans."""
        history = deque(maxlen=4)
        last = 0
        for t in ticks(1.8):
            twist = nav.odom.twist.twist
            if t < .4 or abs(twist.linear.x) > .012 or abs(twist.angular.z) > .035:
                history.clear()
                continue
            if stamp(nav.lower) <= last:
                continue
            last = stamp(nav.lower)
            centre = identify()
            if centre is None:
                history.clear()
                continue
            history.append(centre)
            if len(history) == 4:
                c = np.median(history, axis=0)
                if np.max(np.linalg.norm(history-c, axis=1)) < .03:
                    return c
        return None

    def search():
        """Turn and move between viewpoints until the target is found."""
        visited = []
        for i in range(nav.limit+1):
            pose = base()
            visited.append(pose[:2])
            # Overlapping views cover the low scanner's 120 degree field.
            for turn in range(4):
                if turn:
                    x, y, _ = base()
                    nav.move((x, y, wrap(pose[2]+turn*pi/2)))
                hit = stationary()
                if hit is not None:
                    nav.info(f'FOUND {kind} at {hypot(*hit):.2f} m from live scans.')
                    return hit
            if i >= nav.limit:
                break
            view = choose_view(nav.grid, pose, visited)
            if view is None:
                break
            nav.info('Trying a new search viewpoint.')
            nav.move(view)
        raise RuntimeError('No unique match within search limit.')

    def dock(hit):
        """Drive close to the target and centre it between the open jaws."""
        pose = base()
        target = np.array(to_map(pose, hit))
        if hypot(*hit) > .91:
            yaw = pose[2]+atan2(hit[1], hit[0])
            goal = target-.69*np.array([cos(yaw), sin(yaw)])
            if not clear_area(nav.grid, goal, .35, static=False):
                nav.info('Pickup point blocked. Waiting for a fresh costmap and scans.')
                old_stamp = stamp(nav.grid)
                for _ in ticks(2.5):
                    speed()
                    if stamp(nav.grid) > old_stamp:
                        break
                else:
                    raise RuntimeError('No new pickup costmap. Staying stopped.')
                seen = stationary()
                if seen is None or np.linalg.norm(seen-hit) > .06:
                    raise RuntimeError('Pickup target changed while stopped.')
                pose = base()
                target = np.array(to_map(pose, seen))
                bearing = pose[2]+atan2(seen[1], seen[0])
                for deg in (0, 15, -15, 30, -30, 45, -45, 60, -60):
                    yaw = bearing+np.deg2rad(deg)
                    axis = np.array([cos(yaw), sin(yaw)])
                    goal = target-.69*axis
                    if all(clear_area(nav.grid, target-r*axis, .35, static=False)
                           for r in (.69, .62, .55)):
                        nav.info(f'Clear pickup approach at {deg:+d} degrees.')
                        break
                else:
                    raise RuntimeError('No clear pickup approach. Staying stopped.')
            nav.move((*goal, yaw))
        # Keep Nav2 slow for any corrections near the gripper.
        set_cruise(nav, cruise, 0.18)
        hit = stationary()
        if hit is None or np.linalg.norm(to_map(base(), hit)-target) > .19:
            raise RuntimeError('Lost target after navigation.')
        nav.info('Opening jaws. Centring on the object at low speed.')
        if max(abs(actuate(jaw, 0., 0., .2)[:2])) > .006:
            raise RuntimeError('Jaws did not open.')
        # Local tracking avoids treating an AMCL map correction as object motion.
        def odom_target(centre):
            p = nav.odom.pose.pose
            q = p.orientation
            yaw = atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            return np.array(to_map((p.position.x, p.position.y, yaw), centre))

        target = odom_target(hit)
        last = nav.now()
        # The lower laser has a 25 mm blind zone. Stop slightly earlier on
        # the cylinder, whose full radius reaches the low scan plane.
        dock_x = GRASP_REACH[kind]
        try:
            for _ in ticks(32):
                c = identify()
                if c is None:
                    speed()
                    if nav.now()-last > 1.e9:
                        raise RuntimeError('Lost target during pickup.')
                    continue
                last = nav.now()
                observed = odom_target(c)
                shift = np.linalg.norm(observed-target)
                if shift > .20:
                    raise RuntimeError(f'Target moved during approach by {shift:.3f} m.')
                # The intended object alone may enter the capture region.
                for scan, offset in ((nav.upper, MAIN_X), (nav.lower, LOW_X)):
                    p = points(scan, offset)
                    blocked = ((p[:, 0] > 0) & (p[:, 0] < .39) & (abs(p[:, 1]) < .24)
                               & (np.linalg.norm(p-c, axis=1) > .125))
                    if blocked.any():
                        raise RuntimeError('Unexpected obstacle near gripper.')
                x, y = c
                if x < dock_x-.012:
                    raise RuntimeError('Too close to close the gripper.')
                if x <= dock_x+.002 and abs(y) < .009:
                    break
                error = atan2(y, x)
                v = 0. if abs(error) > .045 else np.clip((x-dock_x+.005)*.75, 0., .120)
                speed(v, np.clip(1.35*error, -.30, .30))
            else:
                raise RuntimeError('Pickup alignment timed out.')
        finally:
            speed()
        c = stationary()
        if c is None or abs(c[0]-dock_x) > .010 or abs(c[1]) > .012:
            raise RuntimeError('Object outside capture window.')

    def stow_forks():
        """Retract the rails and open and lower the jaws after an interrupted fork step."""
        from builtin_interfaces.msg import Duration
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        from .blue_pick import RAILS
        rails = nav.create_publisher(JointTrajectory, '/fork_controller/joint_trajectory', 1)
        for _ in ticks(1.):
            if rails.get_subscription_count():
                break
        point = JointTrajectoryPoint(positions=[0.]*6, time_from_start=Duration(sec=2))
        rails.publish(JointTrajectory(joint_names=RAILS, points=[point]))
        for _ in ticks(5.):
            jaw.publish(Float64(data=0.))
            lift.publish(Float64(data=0.))
            speed()
        q = dict(zip(nav.joints.name, nav.joints.position))
        if any(abs(q.get(k, 1.)) > .010 for k in RAILS):
            state = ', '.join(f'{1000*q.get(k, 0.):.1f}' for k in RAILS)
            raise RuntimeError(f'Forks did not stow (mm: {state}). Check fork_controller.')

    def held():
        """Confirm the jaws still grip the load and the lift is raised."""
        q = feedback()
        if not grip_ok(q) or q[2] < .012:
            raise RuntimeError(f'Gripper feedback lost or jaws slipped. {kind}: '
                               f'jaws {q[0]:.4f}, {q[1]:.4f} m, lift {q[2]:.4f} m.')
        return q

    def grasp():
        """Retry only an empty, lowered cylinder grasp with a fresh detection."""
        for attempt in range(2):
            nav.info(f'Closing jaws around {kind}.')
            q = actuate(jaw, 0., .052, .9)
            nav.info(f'GRIP CHECK {kind}: jaws {q[0]:.4f}, {q[1]:.4f} m.')
            if grip_ok(q):
                break
            if kind != 'cylinder' or min(q[:2]) < .047 or abs(q[2]) > .005:
                raise RuntimeError(f'Grip unconfirmed. Joint positions {q}. No lift.')
            speed()
            opened = actuate(jaw, .052, 0., .65)
            if max(abs(opened[:2])) > .006:
                raise RuntimeError('Could not reopen empty jaws.')
            if attempt:
                raise RuntimeError('Cylinder missed twice. Jaws open, base stopped.')
            nav.info('Jaws closed empty. Checking both scans before one retry.')
            hit = stationary()
            if hit is None or not .214 <= hit[0] <= .45 or abs(hit[1]) > .045:
                raise RuntimeError('Cylinder outside retry window. Jaws open, base stopped.')
            dock(hit)
        actuate(lift, 0., CARRY_HEIGHT, .8)
        q = held()
        nav.info(f'LIFT CHECK {kind}: jaws {q[0]:.4f}, {q[1]:.4f} m, lift {q[2]:.4f} m.')
        return CARRY_HEIGHT

    def green_ready(bay):
        """Return True once the whole held load is inside and clear of earlier loads."""
        return green_drop_ok(bay, base(), placed, kind)

    def settle_green(bay, retry=True):
        """Wait for a full stop, then confirm the release position once more."""
        stable = 0
        for elapsed in ticks(3.):
            held()
            twist = nav.odom.twist.twist
            stable = stable+1 if abs(twist.linear.x) < .015 and abs(twist.angular.z) < .04 else 0
            if stable >= 4 and elapsed >= .35:
                break
            speed()
        else:
            raise RuntimeError('Base still moving. Holding load.')
        if not green_ready(bay):
            raise RuntimeError(f'{kind} not fully inside the bay. Holding it.')
        if kind != 'cylinder':
            nav.info(f'{kind} inside bay. Lowering now.')
            return
        from .blue_delivery import shared_goals
        centre = to_map(base(), (GRASP_REACH['cylinder'], 0.))
        try:
            shared_goals(bay, [*placed, centre])
            nav.info('Cylinder inside bay. Lowering now. Blue slot still free.')
        except RuntimeError:
            depth, _ = bay_frame(bay, centre)
            if not retry or depth >= LANES[kind][1]:
                nav.warn('Green inside. Recheck blue clearance after withdrawal.')
                return
            nav.info('Green stopped short. Rechecking the lane once.')
            straight_in(bay)
            return settle_green(bay, retry=False)

    def enter_green(bay):
        """Align outside, then drive straight in and release wherever it stops inside.

        Nav2's collision monitor halts inside the narrow bay, so the straight entry goes
        to the watchdog, like the pickup alignment. Both raw scans, the bay walls and
        the observed red position are checked on every step at no more than 0.22 m/s.
        """
        nav.info(f'BAY ENTRY {kind}. Checking both scans and the detected bay walls.')

        def send(v=0., w=0.):
            msg = TwistStamped()
            msg.header.stamp = nav.get_clock().now().to_msg()
            msg.twist.linear.x, msg.twist.angular.z = v, w
            entry.publish(msg)
        for attempt in (1, 2):
            align(bay, send)
            # Let the smoother ramp to zero before taking over at the watchdog.
            for _ in ticks(.6):
                held()
                speed()
            pose = base()
            outside = bay_frame(bay, pose)[0]+BODY[1] < -.10
            if abs(wrap(bay.yaw-pose[2])) > (.55 if outside else .30):
                raise RuntimeError('Bay heading outside entry tolerance. Holding load.')
            reason = straight_in(bay)
            d, side = bay_frame(bay, base())
            nav.info(f'BAY STOP {kind}: {reason}. Base depth {d:.3f}, side {side:.3f}.')
            if green_ready(bay) or attempt == 2 or d > -.05:
                return
            nav.info('Load not yet inside. Reversing 0.40 m to retry the lane once.')
            reverse(.40)

    def turn_to(bay, send, yaw, label):
        """Report success only after the turn has settled."""
        stable = 0
        best_error, last_change = 4., 0.
        try:
            for t in ticks(20.):
                held()
                pose = base()
                error = abs(wrap(yaw-pose[2]))
                if error < best_error-.025:
                    best_error, last_change = error, t
                if t-last_change > 2.5:
                    nav.info(f'{label}: turn stopped at {error:.2f} rad.')
                    return False
                if not entry.get_subscription_count():
                    raise RuntimeError('No Nav2 velocity smoother subscriber.')
                twist = nav.odom.twist.twist
                if t < .55 or abs(twist.linear.x) > .02:
                    send()
                    continue
                w = stage_turn(bay, pose, nav.upper, nav.lower, kind, yaw)
                if w is None:
                    nav.info(f'{label}: not enough room to turn on the spot.')
                    return False
                send(0., w)
                stable = stable+1 if w == 0. and abs(twist.angular.z) < .04 else 0
                if stable >= 4:
                    return True
        finally:
            send()
        return False

    def drive_to(point):
        """Drive straight to a point outside the bay, stopping for anything ahead."""
        start = None
        try:
            for t in ticks(25.):
                held()
                x, y, a = base()
                dx, dy = point[0]-x, point[1]-y
                ahead = dx*cos(a)+dy*sin(a)
                start = ahead if start is None else start
                if ahead < .03:
                    return
                for msg, offset in ((nav.upper, MAIN_X), (nav.lower, LOW_X)):
                    cloud = points(msg, offset)
                    if np.any((cloud[:, 0] > 0.) & (cloud[:, 0] < BODY[1]+.10)
                              & (abs(cloud[:, 1]) < BODY[2]+.03) & ~own_returns(cloud, kind)):
                        nav.info('Something ahead while lining up. Continuing from here.')
                        return
                speed(float(np.clip(.6*ahead, .05, .15)),
                      float(np.clip(1.5*wrap(atan2(dy, dx)-a), -.3, .3)))
        finally:
            speed()

    def align(bay, send):
        """Line up on the lane outside the bay, then face it."""
        depth, side = bay_frame(bay, base())
        error = LANES[kind][0]-side
        if abs(error) > .03 and depth > -.75:
            # Not enough run-up to correct sideways. Back straight out first.
            nav.info(f'{error*100:.0f} cm off the lane. Backing up to line up.')
            reverse(min(.60, depth+.85))
        if not can_turn_here(bay, base()):
            nav.info('Close to the mouth. Steering in without turning on the spot.')
            return
        nav.info('ALIGN. Lining up with the lane and facing the detected entrance.')
        depth, side = bay_frame(bay, base())
        if abs(LANES[kind][0]-side) > .03:
            target = lane_point(bay, kind)
            x, y, _ = base()
            if turn_to(bay, send, atan2(target[1]-y, target[0]-x), 'LINE UP'):
                for _ in ticks(.6):
                    held()
                    speed()
                drive_to(target)
        if not turn_to(bay, send, bay.yaw, 'ALIGN'):
            raise RuntimeError('Final bay turn unconfirmed. Holding load.')

    def reverse(distance, loaded=True):
        """Back straight out with the raw rear scan checked on every step."""
        from .blue_delivery import clear_rear

        start = nav.odom.pose.pose.position
        try:
            for _ in ticks(6.+distance/.05):
                if loaded:
                    held()
                current = nav.odom.pose.pose.position
                if hypot(current.x-start.x, current.y-start.y) >= distance:
                    break
                if not clear_rear(nav.upper, BODY[2]+.035):
                    raise RuntimeError('Rear scan obstructed. Staying stopped.')
                speed(-.06)
            else:
                raise RuntimeError('Reverse timed out. Staying stopped.')
        finally:
            speed()
        for _ in ticks(.5):
            speed()

    def straight_in(bay):
        """Drive in along the lane and return the reason for stopping."""
        reason, best, changed, waiting = 'Entry time limit', -9., 0., None
        try:
            for elapsed in ticks(30.):
                held()
                pose = base()
                d = bay_frame(bay, pose)[0]
                if d > best+.01:
                    best, changed = d, elapsed
                fresh = (abs(stamp(nav.upper)-stamp(nav.lower)) <= 130e6
                         and nav.now()-min(stamp(nav.upper), stamp(nav.lower)) <= 250e6)
                step = (green_step(bay, pose, nav.upper, nav.lower, placed, kind) if fresh
                        else ('wait', 'Waiting for synchronised scans'))
                if step[0] == 'stop':
                    reason = step[1]
                    break
                if step[0] == 'wait':
                    speed()
                    waiting = waiting if waiting is not None else elapsed
                    if elapsed-waiting > 3.:
                        reason = step[1]
                        break
                    continue
                waiting = None
                if elapsed-changed > 4.:
                    reason = 'No forward progress'
                    break
                speed(step[1], step[2])
        finally:
            speed()
        return reason

    def carry_to(goal, stage=None, retry=True):
        """Send one Nav2 goal while checking the grip throughout the drive."""
        # Loaded travel has a longer timeout than a short search viewpoint.
        from geometry_msgs.msg import PoseStamped

        held()
        if not nav.ready():
            raise RuntimeError('Stale navigation data before delivery.')
        x, y, yaw = goal
        target = PoseStamped()
        target.header.frame_id = 'map'
        target.header.stamp = nav.get_clock().now().to_msg()
        target.pose.position.x = float(x)
        target.pose.position.y = float(y)
        target.pose.orientation.z = sin(yaw/2)
        target.pose.orientation.w = cos(yaw/2)
        if not nav.goToPose(target):
            raise RuntimeError('Nav2 rejected the delivery goal.')
        # The shared navigator cancels an unfinished action on error or Ctrl+C.
        nav.moving_to_view = True
        start, wall = nav.now(), monotonic()
        deadline = SimDeadline(start, 105., wall)
        report = wall + 5.
        handoff = False
        while not nav.isTaskComplete():
            held()
            if not nav.ready():
                raise RuntimeError('Lost scans, odometry, costmap or Nav2 during delivery.')
            if stage is not None and not handoff and at_green_stage(stage, base(), kind):
                nav.info('Staging position reached. Ending Nav2 goal before alignment.')
                nav.cancelTask()
                handoff = True
                deadline = SimDeadline(nav.now(), 4., monotonic())
            elapsed = (nav.now()-start)*1e-9
            now = monotonic()
            if deadline.expired(nav.now(), now):
                raise RuntimeError(f'Delivery timeout or clock reset after {elapsed:.1f} s sim.')
            if now >= report:
                fb = nav.getFeedback()
                remaining = (f'{fb.distance_remaining:.2f} m remaining'
                             if fb else 'awaiting feedback')
                twist = nav.odom.twist.twist
                nav.info(f'DELIVERY {kind}: {remaining}, odom {twist.linear.x:.2f} m/s, '
                         f'turn {twist.angular.z:.2f} rad/s, lift {feedback()[2]:.4f} m.')
                report = now + 10.
        nav.moving_to_view = False
        if stage is not None and (handoff or at_green_stage(stage, base(), kind)):
            # Handed over at the staging area. The bay entry steers from wherever it stopped.
            return
        if nav.getResult() != TaskResult.SUCCEEDED:
            held()
            x, y, a = base()
            # Nav2 can abort a few centimetres short. The caller checks 0.15 m and 0.24 rad.
            if hypot(x-goal[0], y-goal[1]) <= .15 and abs(wrap(a-goal[2])) <= .24:
                nav.info('Nav2 stopped close to the goal. Continuing with the checks.')
                return
            if not retry:
                raise RuntimeError('Nav2 did not reach the delivery goal. Holding object.')
            nav.info('Nav2 did not reach the goal. Clearing costmaps and trying once more.')
            nav.clearAllCostmaps()
            return carry_to(goal, stage, retry=False)
        held()

    def withdraw():
        """Reverse straight until the released object is clear of the jaws."""
        from .blue_delivery import clear_rear

        # The released object still sits inside Nav2's footprint, which reaches 0.33 m.
        # Its rear is about 0.11 m ahead, so Nav2's BackUp reports a collision once the
        # costmap marks it. The blue delivery withdraws the same way before its BackUp.
        start = nav.odom.pose.pose.position
        try:
            for _ in ticks(8.):
                current = nav.odom.pose.pose.position
                if hypot(current.x-start.x, current.y-start.y) >= .25:
                    break
                if not clear_rear(nav.upper, BODY[2]+.035):
                    raise RuntimeError('Rear scan obstructed after release. Staying stopped.')
                speed(-.07)
            else:
                raise RuntimeError('Initial withdrawal timed out. Staying stopped.')
        finally:
            speed()
        for _ in ticks(.55):
            pass

    def leave_bay(bay):
        """Back out with Nav2 collision checks before turning to look again."""
        nav.info('Jaws open. Withdrawing from the released object.')
        withdraw()
        for attempt in (1, 2):
            along, _ = bay_frame(bay, base())
            distance = along + .57
            if not .30 < distance < 1.5 or not nav.backup_client.wait_for_server(timeout_sec=8.):
                raise RuntimeError('Cannot confirm a safe retreat. Staying stopped.')
            nav.info('Backing out to check the placement.')
            if not nav.backup(backup_dist=float(distance), backup_speed=.160, time_allowance=25):
                nav.info('Nav2 rejected the retreat request.')
                continue
            nav.moving_to_view = True
            deadline = SimDeadline(nav.now(), 30., monotonic())
            while not nav.isTaskComplete():
                if not nav.ready() or deadline.expired(nav.now(), monotonic()):
                    raise RuntimeError('Lost navigation or timed out during retreat.')
            nav.moving_to_view = False
            if bay_frame(bay, base())[0] <= -.40:
                return
            if attempt == 1:
                nav.info('Retreat stopped early. Clearing costmaps and backing once more.')
                nav.clearAllCostmaps()
        # Nav2 can refuse beside a wall. Reverse slowly on the raw rear scan instead.
        along, _ = bay_frame(bay, base())
        nav.info('Nav2 retreat stopped inside the bay. Reversing on the raw rear scan.')
        reverse(min(1.4, along+.57), loaded=False)
        if bay_frame(bay, base())[0] > -.40:
            raise RuntimeError('Could not clear the bay. No turn requested.')

    def confirm_release(bay, released=None):
        """Reacquire the released object with the raw scans from outside."""
        for turn in (0., -.18, .18):
            if turn:
                x, y, _ = base()
                nav.move((x, y, wrap(bay.yaw+turn)))
            centre = stationary()
            if centre is not None and inside_bay(bay, to_map(base(), centre)):
                measured = to_map(base(), centre)
                if triple:
                    depth, side = bay_frame(bay, measured)
                    # Any position inside the bay counts. Later loads plan around it.
                    if not inside_bay(bay, measured):
                        raise RuntimeError('Load outside the bay. Stopping before next load.')
                    nav.info(f'{kind} measured at depth {depth:.2f} m, side {side:.2f} m.')
                    placed.append(measured)
                nav.info(f'PLACEMENT OBSERVED: {kind} inside detected bay.')
                return
        if triple and released is not None:
            # The load is already down. Use its release estimate so the run continues.
            nav.warn(f'{kind} not re-observed. Using its release position.')
            placed.append(released)
            return
        raise RuntimeError('Released but could not verify placement. Check the bay.')

    def run():
        """Wait for all inputs, detect the bay and run the selected delivery cycles."""
        nonlocal kind
        deadline = monotonic()+180
        next_log = 0.
        reason = 'Waiting for navigation, map, scans and gripper controllers.'
        while monotonic() < deadline:
            rclpy.spin_once(nav, timeout_sec=.1)
            if (nav.ready() and nav.empty_map is not None and nav.joints is not None
                    and all(p.get_subscription_count() for p in (drive, jaw, lift))):
                # AMCL can publish a pose before both TF links overlap in time.
                # Keep processing callbacks here, before issuing any motion.
                try:
                    base()
                    feedback()
                except RuntimeError as exc:
                    reason = f'Waiting for startup data. {exc}'
                else:
                    nav.info('Map pose and gripper feedback ready.')
                    break
            else:
                reason = 'Waiting for navigation, map, scans and gripper controllers.'
            if monotonic() >= next_log:
                nav.info(reason)
                next_log = monotonic()+10.
        else:
            raise RuntimeError(f'Startup timed out. {reason}')
        if nav.empty_map.header.frame_id != 'map':
            raise RuntimeError('Expected map frame.')
        bays = find_bays(nav.empty_map)
        if len(bays) != 1:
            raise RuntimeError('Expected one clear bay.')
        resume = nav.declare_parameter('resume_delivery', False).value
        recover_green = nav.declare_parameter('resume_green', False).value
        # Red and green already down: their measured bay positions, depth then side.
        blue_only = list(nav.declare_parameter('resume_blue', [0.]).value)
        if triple and len(blue_only) == 4:
            for depth, side in (blue_only[:2], blue_only[2:]):
                point = to_map((bays[0].x, bays[0].y, bays[0].yaw), (depth, side))
                if not inside_bay(bays[0], point):
                    raise RuntimeError('Resume positions are not inside the bay.')
                placed.append(point)
            nav.info('Resuming at blue. Red and green taken from the last run.')
            from .blue_pick import RAILS
            rails_now = dict(zip(nav.joints.name, nav.joints.position))
            if all(abs(rails_now.get(j, 0.)-.114) < .010 for j in RAILS):
                nav.info('Blue is still on the forks. Skipping the pickup.')
            else:
                stow_forks()
                # The robot may still be parked against the sphere, inside Nav2's footprint.
                nav.info('Backing 0.5 m away from the sphere before searching again.')
                reverse(.50, loaded=False)
            from .blue_pick import mission as blue_mission
            from .blue_delivery import shared_goals
            shared_goals(bays[0], placed)
            set_cruise(nav, cruise, .50)
            return blue_mission(nav, placed)
        if recover_green:
            if not triple or resume:
                raise RuntimeError('Green recovery requires a three-object run.')
            kind = 'cylinder'
            nav.info('Checking the held cylinder and bay alignment before continuing.')
            cycle(bays[0], True, False)
            kind = 'small_sphere'
            red = stationary()
            if red is None:
                raise RuntimeError('Green released. Cannot confirm the earlier red placement.')
            measured = to_map(base(), red)
            d, s = bay_frame(bays[0], measured)
            if not inside_bay(bays[0], measured):
                raise RuntimeError('Red placement uncertain. Stopped.')
            placed.insert(0, measured)
            kind = 'cylinder'
        if triple and resume:
            if not nav.declare_parameter('resume_first_load', False).value:
                raise RuntimeError('Resume only with the first small sphere still held.')
            nav.info('Resuming first delivery. Both rear slots must still be empty.')
        if not recover_green:
            cycle(bays[0], resume, sequence)
        if sequence and not recover_green:
            kind = 'cylinder'
            nav.info('Starting second search: cylinder.')
            cycle(bays[0], False, False)
            nav.info('Both release positions observed. Check both objects in Gazebo.')
        if triple:
            from .blue_pick import mission as blue_mission
            from .blue_delivery import shared_goals
            shared_goals(bays[0], placed)
            nav.info('Two rear placements observed. Searching for the large sphere.')
            set_cruise(nav, cruise, .50)
            return blue_mission(nav, placed)
        return 0

    def cycle(bay, resume, deep):
        """Pick up one object, carry it into the bay and release it."""
        goals = rear_goals(bay, kind) if triple else delivery_goals(bay, deep)
        if triple:
            from .blue_pick import RAILS
            feedback()
            rails = dict(zip(nav.joints.name, nav.joints.position))
            if not all(abs(rails.get(j, float('inf'))) < .010 for j in RAILS):
                # Force-controlled slides can settle a few mm out after spawning.
                nav.info('Stowing the fork slides before using the jaws.')
                stow_forks()
        if resume:
            if not deliver:
                raise RuntimeError('Resume requires deliver:=true.')
            nav.info('BAY DETECTED. Checking the existing grip without opening the jaws.')
            for _ in ticks(.6):
                held()
                twist = nav.odom.twist.twist
                if abs(twist.linear.x) > .02 or abs(twist.angular.z) > .05:
                    raise RuntimeError('Base still moving. Wait for a complete stop.')
            height = float(feedback()[2])
            if height >= .017:
                nav.info('Lowering the held object slightly to clear the navigation scan.')
                actuate(lift, height, CARRY_HEIGHT, .5)
                height = float(held()[2])
                if height >= .017:
                    raise RuntimeError('Lift still near scan height. Holding object.')
            nav.info(f'Grip check passed. Lift {height:.3f} m. Skipping pickup.')
        else:
            nav.info(f'BAY DETECTED. Searching for {kind}. Keep teleop off.')
            q = feedback()
            if max(abs(q)) > .007:
                raise RuntimeError('Start with open, lowered gripper and no payload.')
            set_cruise(nav, cruise, 0.50)
            dock(search())
            height = grasp()
        if deliver:
            nav.info('Carrying to the detected bay.')
            if resume:
                # Avoid backing out if the last goal was already inside the entrance.
                x, y, _ = base()
                along, across = bay_frame(bay, (x, y))
                _, lane = bay_frame(bay, goals[0])
                if along >= -.60 and abs(across-lane) < .13:
                    goals = goals[1:]
            # In the three-object run both jaw loads stage outside and drive straight in.
            green = triple
            if green:
                goals = [] if resume else goals[:1]
            for goal in goals:
                held()
                # Use full cruise only on the open-floor leg.
                set_cruise(nav, cruise, .22 if not green and goal == goals[-1] else .50)
                if not clear_area(nav.grid, goal[:2], .28 if triple else .34, static=False):
                    raise RuntimeError('Bay approach blocked. Holding object.')
                x, y, a = base()
                if hypot(x-goal[0], y-goal[1]) > .08 or abs(wrap(a-goal[2])) > .12:
                    carry_to(goal, bay if green else None)
                held()
                x, y, a = base()
                if green:
                    # The bay entry corrects any remaining offset or heading itself.
                    break
                if hypot(x-goal[0], y-goal[1]) > .15 or abs(wrap(a-goal[2])) > .24:
                    raise RuntimeError('Bay pose outside tolerance. Holding object.')
            held()
            if green:
                if resume and green_ready(bay):
                    nav.info('Green already inside bay. No forward command needed.')
                else:
                    enter_green(bay)
                settle_green(bay)
            if not inside_bay(bay, to_map(base(), (GRASP_REACH[kind], 0.))):
                raise RuntimeError('Estimated gripper position outside bay. Holding object.')
        else:
            nav.info('Pickup test. Holding for 3 simulated seconds.')
            for _ in ticks(3.):
                held()
        released = to_map(base(), (GRASP_REACH[kind], 0.))
        nav.info('Lowering the gripper.')
        if actuate(lift, height, 0., .85)[2] > .006:
            raise RuntimeError('Lift did not lower. Holding jaws.')
        if max(abs(actuate(jaw, .052, 0., .85)[:2])) > .006:
            raise RuntimeError('Release unconfirmed.')
        nav.info('JAWS OPEN. Check the object in Gazebo. Base stopped.')
        if sequence:
            leave_bay(bay)
            confirm_release(bay, released)
        return 0

    try:
        return run()
    finally:
        if rclpy.ok():
            speed()


def main(args=None):
    """Reuse the tested Nav2 navigator and cancellation handling."""
    from .search import main as navigate
    return navigate(args=args, mission=mission)
