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
    side = .16 if kind == 'small_sphere' else -.16
    depth = min(.87 if kind == 'cylinder' else 1., bay.depth-.29) - GRASP_REACH[kind]
    return [(float(bay.x+d*cos(bay.yaw)-side*sin(bay.yaw)),
             float(bay.y+d*sin(bay.yaw)+side*cos(bay.yaw)), float(bay.yaw))
            for d in (-.68, depth)]


def green_fits(bay, centre, red=()):
    """Reserve a clear circle for blue near the mouth and the rear left for red."""
    d, s = bay_frame(bay, centre)
    return (inside_bay(bay, centre) and .73 <= d <= bay.depth-.22
            and -.25 <= s <= -.095
            and all(hypot(centre[0]-x, centre[1]-y) > .245 for x, y in red)
            and any(hypot(d-.435, s-offset) > .452 for offset in (.06, .09, .11)))


def can_set_down(bay, pose, red=()):
    """Check the stationary load separately from the space needed to drive forward."""
    centre = to_map(pose, (GRASP_REACH['cylinder'], 0.))
    d, side = bay_frame(bay, centre)
    if (not inside_bay(bay, centre) or not .70 < d < bay.depth-.25
            or not -bay.width/2+.19 < side < -.085
            or any(hypot(centre[0]-x, centre[1]-y) <= .25 for x, y in red)):
        return False
    from .blue_delivery import shared_goals
    try:
        shared_goals(bay, [*red, centre])
    except RuntimeError:
        return False
    return True


class LaneBlocked(RuntimeError):
    """The forward sweep contains an unexpected return."""


def entry_command(bay, pose, upper, lower, placed):
    """Follow the detected bay axis. Stop for a clear drop or a blocked sweep."""
    depth, side = bay_frame(bay, pose)
    heading = wrap(pose[2]-bay.yaw)
    centre = to_map(pose, (GRASP_REACH['cylinder'], 0.))
    if abs(heading) < .17 and green_fits(bay, centre, placed):
        return 0., 0.
    if (not -.85 < depth < .68 or abs(side+.16) > .095 or abs(heading) > .23
            or abs(side)+.21+.33*abs(sin(heading)) > bay.width/2-.025):
        raise RuntimeError(f'Green lane misaligned: depth {depth:.3f}, side {side:.3f}, '
                           f'heading {heading:.3f}. Holding cylinder.')
    for msg, offset in ((upper, MAIN_X), (lower, LOW_X)):
        cloud = points(msg, offset)
        radii = np.linalg.norm(cloud-[GRASP_REACH['cylinder'], 0.], axis=1)
        load = abs(radii-.10) < .018
        if np.count_nonzero(load) < 5:
            raise RuntimeError('Cylinder arc missing. Holding position.')
        if np.any((cloud[:, 0] > 0.) & (cloud[:, 0] < .435)
                  & (abs(cloud[:, 1]) < .23) & ~load):
            raise LaneBlocked('Obstacle in green entry lane.')
    steer = np.clip(1.6*(-.16-side)-1.5*heading, -.20, .20)
    return float(np.clip(.85*(.69-depth), .045, .22)), float(steer)


def at_green_stage(bay, pose):
    """Hand over position control before Nav2 starts its final yaw correction."""
    d, s = bay_frame(bay, pose)
    return abs(d+.68) <= .105 and abs(s+.16) <= .080


def stage_turn(bay, pose, upper, lower):
    """Rotate only outside the bay, with a clear swept disc and bounded speed."""
    if not at_green_stage(bay, pose):
        raise RuntimeError('Outside the green staging area. Holding cylinder.')
    error = wrap(bay.yaw-pose[2])
    if abs(error) <= .045:
        return 0.
    for scan, offset in ((upper, MAIN_X), (lower, LOW_X)):
        cloud = points(scan, offset)
        load = abs(np.linalg.norm(cloud-[GRASP_REACH['cylinder'], 0.], axis=1)-.10) < .018
        if np.count_nonzero(load) < 5:
            raise RuntimeError('Cannot confirm cylinder before turning.')
        if np.any((np.linalg.norm(cloud, axis=1) < .41) & ~load):
            raise RuntimeError('Insufficient clearance to turn at the entrance.')
    return float(np.clip(.95*error, -.38, .38))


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
                raise RuntimeError('Pickup approach is obstructed.')
            nav.move((*goal, yaw))
        # Keep Nav2 slow for any corrections near the gripper.
        set_cruise(nav, cruise, 0.18)
        hit = stationary()
        if hit is None or np.linalg.norm(to_map(base(), hit)-target) > .19:
            raise RuntimeError('Lost target after navigation.')
        nav.info('Opening jaws. Centring on the object at low speed.')
        if max(abs(actuate(jaw, 0., 0., .2)[:2])) > .006:
            raise RuntimeError('Jaws did not open.')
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
                if np.linalg.norm(to_map(base(), c)-target) > .20:
                    raise RuntimeError('Target moved during approach.')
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
        pose = base()
        return can_set_down(bay, pose, placed)

    def settle_green(bay):
        stable = 0
        for elapsed in ticks(2.):
            held()
            twist = nav.odom.twist.twist
            stable = stable+1 if abs(twist.linear.x) < .012 and abs(twist.angular.z) < .035 else 0
            if stable >= 4 and elapsed >= .35:
                if not green_ready(bay):
                    raise RuntimeError('Cylinder outside clear release area after stopping.')
                nav.info('Cylinder inside bay. Lowering now, then measuring space for blue.')
                return
        raise RuntimeError('Base still moving. Keeping cylinder held.')

    def enter_green(bay):
        """Use the Nav2 smoother, collision monitor and watchdog for straight entry."""
        nav.info('GREEN ENTRY. Checking both scans and the detected bay walls.')
        def send(v=0., w=0.):
            msg = TwistStamped()
            msg.header.stamp = nav.get_clock().now().to_msg()
            msg.twist.linear.x, msg.twist.angular.z = v, w
            entry.publish(msg)
        best, changed = -2., 0.
        try:
            if at_green_stage(bay, base()):
                nav.info('GREEN ALIGN. Turning once to face the detected entrance.')
                stable = 0
                best_error, last_change = 4., 0.
                for t in ticks(15.):
                    held()
                    pose = base()
                    error = abs(wrap(bay.yaw-pose[2]))
                    if error < best_error-.025:
                        best_error, last_change = error, t
                    if t-last_change > 2.5:
                        raise RuntimeError('Green alignment made no progress. Stopped.')
                    if not entry.get_subscription_count():
                        raise RuntimeError('No Nav2 velocity smoother subscriber.')
                    twist = nav.odom.twist.twist
                    if t < .55 or abs(twist.linear.x) > .02:
                        send()
                        continue
                    w = stage_turn(bay, pose, nav.upper, nav.lower)
                    send(0., w)
                    stable = stable+1 if w == 0. and abs(twist.angular.z) < .04 else 0
                    if stable >= 4:
                        break
                else:
                    raise RuntimeError('Green alignment timed out. Stopped.')
            for elapsed in ticks(18.):
                held()
                pose = base()
                d, side = bay_frame(bay, pose)
                if d > best+.01:
                    best, changed = d, elapsed
                if (abs(stamp(nav.upper)-stamp(nav.lower)) > 130e6
                        or nav.now()-min(stamp(nav.upper), stamp(nav.lower)) > 250e6):
                    send()
                    if elapsed-changed > 2.:
                        raise RuntimeError('Green entry stopped for unsynchronised scans.')
                    continue
                try:
                    v, w = entry_command(bay, pose, nav.upper, nav.lower, placed)
                except LaneBlocked as exc:
                    send()
                    if not can_set_down(bay, pose, placed):
                        raise RuntimeError(f'{exc} Base depth {d:.3f}, side {side:.3f}.') from exc
                    nav.info(f'{exc} Stopping here to lower the cylinder.')
                    return
                if not v:
                    nav.info(f'Green release area reached: depth {d:.3f}, side {side:.3f}.')
                    return
                if not entry.get_subscription_count():
                    raise RuntimeError('No Nav2 velocity smoother subscriber.')
                if elapsed-changed > 2.:
                    if can_set_down(bay, pose, placed):
                        return
                    raise RuntimeError(f'Green entry blocked at depth {d:.3f}, side {side:.3f}.')
                send(v, w)
            raise RuntimeError('Green entry timed out. Holding cylinder.')
        finally:
            send()

    def carry_to(goal, stage=None):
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
            if stage is not None and not handoff and at_green_stage(stage, base()):
                nav.info('Green staging position reached. Ending Nav2 goal before alignment.')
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
        if stage is not None and at_green_stage(stage, base()):
            return
        if nav.getResult() != TaskResult.SUCCEEDED:
            raise RuntimeError('Nav2 did not reach the delivery goal. Holding object.')
        held()

    def leave_bay(bay):
        """Back out with Nav2 collision checks before turning to look again."""
        along, _ = bay_frame(bay, base())
        distance = along + .57
        if not .45 < distance < 1.5 or not nav.backup_client.wait_for_server(timeout_sec=8.):
            raise RuntimeError('Cannot confirm a safe retreat. Staying stopped.')
        nav.info('Jaws open. Backing out to check the placement.')
        if not nav.backup(backup_dist=float(distance), backup_speed=.160, time_allowance=25):
            raise RuntimeError('Retreat rejected.')
        nav.moving_to_view = True
        deadline = SimDeadline(nav.now(), 30., monotonic())
        while not nav.isTaskComplete():
            if not nav.ready() or deadline.expired(nav.now(), monotonic()):
                raise RuntimeError('Lost navigation or timed out during retreat.')
        nav.moving_to_view = False
        if nav.getResult() != TaskResult.SUCCEEDED or bay_frame(bay, base())[0] > -.40:
            raise RuntimeError('Could not clear the bay. No turn requested.')

    def confirm_release(bay):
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
                    sign = 1 if kind == 'small_sphere' else -1
                    valid = (inside_bay(bay, measured) if kind == 'cylinder'
                             else depth >= .89 and sign*side >= .09)
                    if not valid:
                        raise RuntimeError('Small load outside rear slot. Stopping before next load.')
                    placed.append(measured)
                nav.info(f'PLACEMENT OBSERVED: {kind} inside detected bay.')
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
            if not inside_bay(bays[0], measured) or d < .89 or s < .09:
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
            if not all(abs(rails.get(j, float('inf'))) < .006 for j in RAILS):
                raise RuntimeError('Expected six retracted rails before using the jaws.')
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
            green = triple and kind == 'cylinder'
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
                if green and at_green_stage(bay, (x, y, a)):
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
        nav.info('Lowering the gripper.')
        if actuate(lift, height, 0., .85)[2] > .006:
            raise RuntimeError('Lift did not lower. Holding jaws.')
        if max(abs(actuate(jaw, .052, 0., .85)[:2])) > .006:
            raise RuntimeError('Release unconfirmed.')
        nav.info('JAWS OPEN. Check the object in Gazebo. Base stopped.')
        if sequence:
            leave_bay(bay)
            confirm_release(bay)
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
