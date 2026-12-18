"""Pick up the large sphere with optional transport and placement."""

from math import atan2, pi, sqrt
from time import monotonic

import numpy as np

from .approach import approach
from .search import SimDeadline
from .large_sphere import (LOW_X, LOW_Z, MAIN_X, MAIN_Z, RADIUS,
                           find_candidates, low_agrees, points, section_radius)

# Robot-relative dimensions derived from the deployed contact pads, in metres.
REACH = .520
RAILS = [f'{side}_rail_{i}_joint' for side in ('left', 'right') for i in range(1, 4)]
FINGERS = ['left_finger_joint', 'right_finger_joint']
LIFT = 'gripper_lift_joint'


def target(upper, lower):
    """Reject ambiguous scans, unrelated obstacles and an unconfirmed lower arc."""
    hits = find_candidates(upper)
    if len(hits) != 1 or not low_agrees(lower, hits[0]):
        return None
    centre = hits[0]
    for scan, offset, z in ((upper, MAIN_X, MAIN_Z), (lower, LOW_X, LOW_Z)):
        cloud = points(scan, offset)
        own = np.abs(np.linalg.norm(cloud-centre, axis=1)-section_radius(z)) < .026
        blocked = ((cloud[:, 0] > .09) & (cloud[:, 0] < .62)
                   & (np.abs(cloud[:, 1]) < .24) & ~own)
        if blocked.any():
            raise RuntimeError('Unexpected return in front of jaws. Stopping.')
    return centre


def estimate_gap(upper, lower):
    """Estimate floor clearance from the low slice of the tracked 300 mm radius ball."""
    hits = find_candidates(upper)
    if len(hits) != 1:
        return None
    x, y = hits[0]
    if abs(x-REACH) > .018 or abs(y) > .018:
        return None
    cloud = points(lower, LOW_X)
    # Use the front of the arc, avoiding the edges and the fork guides.
    part = cloud[(np.abs(cloud[:, 1]-y) < .070) & (cloud[:, 0] < x)]
    if len(part) < 15:
        return None
    radii = np.hypot(part[:, 0]-x, part[:, 1]-y)
    radius = float(np.median(radii))
    if not .09 < radius < .17 or np.percentile(abs(radii-radius), 85) > .009:
        return None
    return LOW_Z + sqrt(RADIUS**2-radius**2) - RADIUS


def mission(nav, placed=()):
    """Use live scans to dock with stowed forks, then lift with the base stopped."""
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from rclpy.duration import Duration
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    delivery = None
    if nav.declare_parameter('deliver_blue', False).value:
        from .blue_delivery import Delivery
        delivery = Delivery(nav, placed)
    drive = nav.create_publisher(TwistStamped, '/cmd_vel', 1)
    jaws = nav.create_publisher(Float64, '/gripper/position_cmd', 1)
    lift = nav.create_publisher(Float64, '/gripper/lift_cmd', 1)
    rails = nav.create_publisher(JointTrajectory, '/fork_controller/joint_trajectory', 1)
    from control_msgs.action import FollowJointTrajectory
    from controller_manager_msgs.srv import SwitchController
    from rclpy.action import ActionClient
    fork_action = ActionClient(nav, FollowJointTrajectory,
                               '/fork_controller/follow_joint_trajectory')
    switcher = nav.create_client(SwitchController, '/controller_manager/switch_controller')
    nav.fork_state = None
    nav.create_subscription(JointState, '/joint_states',
                            lambda m: setattr(nav, 'fork_state', m), qos_profile_sensor_data)

    def velocity(v=0., w=0.):
        """Send a stamped final alignment command through the existing watchdog."""
        cmd = TwistStamped()
        cmd.header.stamp = nav.get_clock().now().to_msg()
        cmd.twist.linear.x, cmd.twist.angular.z = float(v), float(w)
        drive.publish(cmd)

    def stamp(m):
        """Read simulated time from a ROS message."""
        return Time.from_msg(m.header.stamp).nanoseconds

    def joints():
        """Require fresh positions from the actual fork robot."""
        msg = nav.fork_state
        if msg is None or not -1e8 <= nav.now()-stamp(msg) <= 5e8:
            raise RuntimeError('Missing or stale fork feedback.')
        q = dict(zip(msg.name, msg.position))
        if not all(np.isfinite(q.get(k, np.nan)) for k in RAILS+FINGERS+[LIFT]):
            raise RuntimeError('Missing fork joints. Use blue_pick.launch.py.')
        return q

    def ticks(seconds, still=True):
        """Bound motion using simulation time and a separate stalled-VM deadline."""
        start = last = nav.now()
        deadline = SimDeadline(start, seconds+1., monotonic())
        while rclpy.ok() and not deadline.expired(nav.now(), monotonic()):
            rclpy.spin_once(nav, timeout_sec=.05)
            now = nav.now()
            if now < last:
                raise RuntimeError('Clock reset.')
            if now-last < 4e7:
                continue
            if not nav.ready():
                raise RuntimeError('Stale navigation input during blue trial.')
            last = now
            if still:
                velocity()
                twist = nav.odom.twist.twist
                if abs(twist.linear.x) > .015 or abs(twist.angular.z) > .04:
                    raise RuntimeError('Base moved during fork test.')
            yield (now-start)/1e9
            if now-start >= seconds*1e9:
                return
        raise RuntimeError('Simulation time stalled.')

    def align():
        """Centre the stowed mechanism using the two measured arcs."""
        count = 0
        last = nav.now()
        seen = 0
        try:
            for _ in ticks(30, still=False):
                upper, lower = nav.upper, nav.lower
                if nav.now()-last > 1.2e9:
                    raise RuntimeError('Lost blue sphere while aligning.')
                if (abs(stamp(upper)-stamp(lower)) > 120000000 or
                        nav.now()-min(stamp(upper), stamp(lower)) > 250000000):
                    velocity()
                    continue
                c = target(upper, lower)
                if c is None:
                    count = 0
                    velocity()
                    continue
                last = nav.now()
                x, y = c
                if x < REACH-.007 or x > 1.2 or abs(atan2(y, x)) > .48:
                    raise RuntimeError(f'Outside docking window x={x:.3f}, y={y:.3f}.')
                if x <= REACH+.005 and abs(y) < .005:
                    velocity()
                    if stamp(lower) > seen:
                        seen = stamp(lower)
                        count += 1
                    if count >= 5:
                        nav.info(f'BLUE ALIGNED. Centre x={x:.3f}, y={y:.3f} m.')
                        return
                    continue
                count = 0
                angle = atan2(y, x)
                v = 0. if abs(angle) > .035 else np.clip(.75*(x-REACH), 0., .12)
                velocity(v, np.clip(1.5*angle, -.28, .28))
            raise RuntimeError('Blue alignment timed out.')
        finally:
            velocity()

    def measure():
        """Compare independent paired scans while the base is stationary."""
        samples = []
        a = b = nav.now()
        for _ in ticks(2.5):
            up, low = stamp(nav.upper), stamp(nav.lower)
            if min(up-a, low-b) <= 0 or abs(up-low) > 120000000:
                continue
            a, b = up, low
            gap = estimate_gap(nav.upper, nav.lower)
            if gap is not None:
                samples.append(gap)
            if len(samples) >= 7:
                if np.ptp(samples) < .006:
                    return float(np.median(samples))
                samples.pop(0)
        raise RuntimeError('No stable height estimate. Inspect the sphere in Gazebo.')

    def send_rails(value, duration):
        """Command the rails through the controller's action, else its topic."""
        point = JointTrajectoryPoint(positions=[value]*6,
                                     time_from_start=Duration(seconds=duration).to_msg())
        trajectory = JointTrajectory(joint_names=RAILS, points=[point])
        if fork_action.wait_for_server(timeout_sec=2.):
            goal = FollowJointTrajectory.Goal()
            goal.trajectory = trajectory
            future = fork_action.send_goal_async(goal)
            for _ in ticks(3.):
                if future.done():
                    break
            if future.done() and future.result() is not None and future.result().accepted:
                nav.info('Fork controller accepted the rail goal.')
                return
            nav.info('Fork controller did not accept the rail goal. Using its topic.')
        rails.publish(trajectory)

    def restart_forks():
        """Deactivate and reactivate only the fork controller to clear a stuck state."""
        if not switcher.wait_for_service(timeout_sec=5.):
            nav.info('Controller manager switch service unavailable.')
            return
        for off, on in ((['fork_controller'], []), ([], ['fork_controller'])):
            request = SwitchController.Request()
            request.deactivate_controllers, request.activate_controllers = off, on
            request.strictness = SwitchController.Request.BEST_EFFORT
            future = switcher.call_async(request)
            for _ in ticks(5.):
                if future.done():
                    break
            ok = future.done() and future.result() is not None and future.result().ok
            nav.info(f'Fork controller {"stopped" if off else "started"}: '
                     f'{"ok" if ok else "unconfirmed"}.')

    def actuate(label, pub, value, duration, expected, extra=3., rail_tol=.006):
        """Wait for all joints to settle, allowing some lift deflection under load."""
        nav.info(label)
        if not pub.get_subscription_count():
            raise RuntimeError('Missing actuator subscriber.')
        if pub is rails:
            send_rails(value, duration)
        else:
            pub.publish(Float64(data=value))
        stable = 0
        for elapsed in ticks(duration+extra):
            q = joints()
            good = (all(abs(q[k]-expected[0]) < rail_tol for k in RAILS)
                    and all(abs(q[k]-expected[1]) < .006 for k in FINGERS)
                    and abs(q[LIFT]-expected[2]) < (.008 if pub is lift and value > 0 else .003))
            stable = stable+1 if good and elapsed >= duration else 0
            if stable >= 5:
                return q
        state = ', '.join(f'{k.replace("_joint", "")} {1000*q[k]:.1f}'
                          for k in RAILS+FINGERS+[LIFT])
        raise RuntimeError(f'{label} unconfirmed. Joints in mm: {state}.')

    def release(phase):
        """Lower the ball before opening the supports and retracting the rails."""
        if phase == 'lower':
            for elapsed in ticks(3.):
                joints()
                u = min(1., elapsed/3.)
                lift.publish(Float64(data=.015*(1.-u*u*(3.-2.*u))))
            actuate('Lower forks', lift, 0., .7, (.114, .055, 0.))
        elif phase == 'open':
            for elapsed in ticks(1.5):
                joints()
                u = min(1., elapsed/1.5)
                jaws.publish(Float64(data=.055*(1.-u*u*(3.-2.*u))))
            actuate('Open supports', jaws, 0., .8, (.114, 0., 0.))
        elif phase == 'retract':
            actuate('Retract rails', rails, 0., 1.6, (0., 0., 0.))
        else:
            raise RuntimeError('Unknown release command.')

    def pick(pose, match):
        """Verify the lift before permitting any requested delivery."""
        approach(nav, pose, match)
        nav.info('BLUE ALIGNMENT. Tracking both scans.')
        align()
        pose, match, _ = nav.observe()
        if (match is None or match[1] < 3 or abs(match[0][0]-REACH) > .007
                or abs(match[0][1]) > .006 or target(nav.upper, nav.lower) is None):
            raise RuntimeError('Docking precision insufficient. Forks remain retracted.')
        before = measure()
        if abs(before) > .005:
            raise RuntimeError('Could not establish a floor-level baseline.')
        try:
            actuate('Extending forks under the sphere.', rails, .114, 1.6, (.114, 0., 0.),
                    extra=8., rail_tol=.006)
        except RuntimeError as exc:
            # Report which joint fell short, restart the fork controller and try once more.
            nav.info(f'{exc} Restarting the fork controller to retry once.')
            restart_forks()
            actuate('Retract rails', rails, 0., 1.6, (0., 0., 0.), extra=8., rail_tol=.006)
            actuate('Extending forks under the sphere (retry).', rails, .114, 2.4,
                    (.114, 0., 0.), extra=10., rail_tol=.006)
        if abs(measure()-before) > .004:
            raise RuntimeError('Sphere shifted during extension.')
        actuate('Closing supports.', jaws, .055, .7, (.114, .055, 0.))
        if abs(measure()-before) > .004:
            raise RuntimeError('Sphere shifted during closure.')
        q = actuate('Raising forks.', lift, .015, .5, (.114, .055, .015))
        after = measure()
        rise = after-before
        nav.info(f'BLUE LIFT. Joint {1000*q[LIFT]:.1f} mm, estimated sphere rise '
                 f'{1000*rise:.1f} mm.')
        if not .003 < rise < .018 or after < .003:
            raise RuntimeError('Lift unconfirmed. Base stopped. Inspect the forks.')
        if delivery is not None:
            nav.info('BLUE LIFT OBSERVED. Starting delivery checks.')
            return delivery.run(joints, measure, release, ticks, velocity)
        nav.info('BLUE LIFT OBSERVED. Holding still for inspection. No delivery commanded.')
        return 0

    if placed and delivery is None:
        raise RuntimeError('Missing blue delivery setting.')
    deadline = monotonic()+90
    while monotonic() < deadline:
        rclpy.spin_once(nav, timeout_sec=.1)
        if (nav.fork_state and (delivery is None or delivery.grid is not None)
                and all(p.get_subscription_count() for p in (drive, rails, jaws, lift))):
            break
    else:
        raise RuntimeError('Waiting for fork hardware timed out.')
    q = joints()
    from .blue_delivery import fork_loaded
    if placed and delivery is not None and fork_loaded(q):
        nav.info('Blue is already on the forks. Continuing the delivery.')
        return delivery.run(joints, measure, release, ticks, velocity)
    if any(abs(q[k]) > .010 for k in RAILS) or any(abs(q[k]) > .006 for k in FINGERS+[LIFT]):
        raise RuntimeError('Start with open jaws and stowed forks.')
    try:
        if placed:
            # Leave the bay facing open floor for a fresh two-scan search.
            x, y, yaw = delivery.pose()
            nav.move((x, y, yaw+pi))
        return nav.search(on_found=pick)
    finally:
        if rclpy.ok():
            velocity()


def main(args=None):
    """Use the shared Nav2 activation and goal cancellation logic."""
    from .search import main as navigate
    return navigate(args=args, mission=mission)
