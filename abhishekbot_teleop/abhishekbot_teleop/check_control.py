"""Exercise the empty gripper and drive a short distance in an isolated simulation."""

from math import hypot, isfinite
from time import monotonic


def main(args=None):
    """Require fresh feedback for each step. Stop on a timeout or missing feedback."""
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import JointState, LaserScan
    from std_msgs.msg import Float64

    rclpy.init(args=args)
    node = Node('check_control')
    log = node.get_logger()
    data = {}
    for name, kind in [('joint_states', JointState), ('odom', Odometry),
                       ('scan', LaserScan), ('object_scan', LaserScan)]:
        node.create_subscription(kind, '/' + name,
                                 lambda msg, key=name: data.update({key: msg}),
                                 qos_profile_sensor_data)
    vel = node.create_publisher(TwistStamped, '/cmd_vel', 1)
    jaw = node.create_publisher(Float64, '/gripper/position_cmd', 1)
    lift = node.create_publisher(Float64, '/gripper/lift_cmd', 1)

    def now():
        """Return the current simulated time in nanoseconds."""
        return node.get_clock().now().nanoseconds

    def drive(speed=0.0):
        """Publish one stamped forward velocity command."""
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.twist.linear.x = speed
        vel.publish(msg)

    def ready():
        """Check that joint states, odometry and both scans are fresh."""
        return (len(data) == 4 and now() > 0 and
                all(-1e8 < now() - Time.from_msg(m.header.stamp).nanoseconds < 6e8
                    for m in data.values()))

    def joints():
        """Return the latest joint positions by name."""
        return dict(zip(data['joint_states'].name, data['joint_states'].position))

    def check_joint(label, pub, target, names):
        """Send one gripper target and wait for the joints to reach it."""
        log.info(label)
        start, deadline = now(), monotonic() + 75
        last = -1000000000
        while monotonic() < deadline and now() - start < 4e9:
            rclpy.spin_once(node, timeout_sec=0.05)
            if not ready() or now() < start:
                raise RuntimeError('Missing or stale sensor feedback during ' + label)
            if last < 0 or now() - last > 12e8:
                pub.publish(Float64(data=target))
                last = now()
            if now() - start > 4e8 and all(
                    abs(joints()[key] - target) < .003 for key in names):
                return
        raise RuntimeError(label + ' failed. Measured joints: ' + str(joints()))

    try:
        if not node.get_parameter('use_sim_time').value:
            raise RuntimeError('This test requires simulated time.')
        deadline = monotonic() + 150
        while not ready() or not all(p.get_subscription_count() for p in (jaw, lift, vel)):
            rclpy.spin_once(node, timeout_sec=0.1)
            if monotonic() > deadline:
                raise RuntimeError('Waiting for commands, clock, odometry, scans or joint states. '
                                   'Received: ' + str(sorted(data)))
        if node.count_publishers('/cmd_vel') != 1:
            raise RuntimeError('Another drive source is present. Run only this trial.')
        fingers = ['left_finger_joint', 'right_finger_joint']
        slide = ['gripper_lift_joint']
        wheels = ['left_wheel_joint', 'right_wheel_joint']
        if any(abs(joints()[key]) > .005 for key in fingers + slide):
            raise RuntimeError('Start with empty open jaws and a lowered lift.')
        check_joint('Closing empty jaws by 40 mm each', jaw, .04, fingers)
        check_joint('Raising lift by 15 mm', lift, .015, slide)
        check_joint('Lowering lift', lift, 0., slide)
        check_joint('Opening jaws', jaw, 0., fingers)
        start = data['odom'].pose.pose.position
        initial = joints()
        if hypot(start.x, start.y) > .05:
            raise RuntimeError('Expected the odometry origin on the start pad.')
        log.info('Checking forward travel from the start pad at 0.10 m/s.')
        begin, last = now(), -1000000000
        deadline = monotonic() + 65
        while now() - begin < 2.5e9 and monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if not ready() or now() < begin:
                raise RuntimeError('Stale feedback or clock reset.')
            if data['odom'].pose.pose.position.x - start.x >= .075:
                break
            if now() - last >= 4e7:
                drive(.10)
                last = now()
        else:
            raise RuntimeError('No forward progress. Check /drive/guarded_cmd_vel and /odom.')
        drive()
        stop = now()
        deadline = monotonic() + 40
        while now() - stop < 8e8 and monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        odom = data['odom']
        if (not ready() or now() - stop < 8e8 or
                abs(odom.twist.twist.linear.x) > .015 or
                abs(odom.twist.twist.angular.z) > .05 or
                not all(joints()[k] - initial[k] > .5 for k in wheels)):
            raise RuntimeError('Wheel feedback or stop check failed.')
        distance = odom.pose.pose.position.x - start.x
        if not isfinite(distance) or not .06 < distance < .20:
            raise RuntimeError('Unexpected final odometry.')
        log.info(f'CONTROL CHECK PASSED. Empty jaws, lift, wheels and stop. '
                 f'Forward odometry: {distance:.3f} m. Verify motion in Gazebo.')
        return 0
    except (RuntimeError, KeyError) as exc:
        log.error('CONTROL CHECK FAILED: ' + str(exc))
        return 1
    except KeyboardInterrupt:
        return 1
    finally:
        if rclpy.ok():
            drive()
        node.destroy_node()
        rclpy.try_shutdown()
