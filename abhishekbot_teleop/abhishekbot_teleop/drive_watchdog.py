"""Guard the ros2_control velocity pair and publish encoder-based base odometry."""

from math import cos, isfinite, sin
from time import monotonic


# Wheel geometry and limits in the URDF, relative to base_footprint.
RADIUS, TRACK, OFFSET = .065, .33, .08
WHEELS = ('left_wheel_joint', 'right_wheel_joint')


def expired(sim, wall, stamp, advanced):
    """Reject old commands in simulation time, or a frozen simulation clock."""
    return stamp <= 0 or not -.10 <= sim - stamp <= .35 or wall - advanced >= 30.


def limit(value, low, high):
    """Clamp one finite command."""
    return min(high, max(low, value))


def wheel_rates(v, w):
    """Convert body speed to joint rates in controller order."""
    v = limit(v, -.35, .50)
    half = limit(w, -1., 1.) * TRACK / 2
    return [(v - half) / RADIUS, (v + half) / RADIUS]


def integrate(pose, left, right):
    """Integrate wheel increments at the axle, then shift to base_footprint."""
    x, y, yaw = pose
    ds = RADIUS * (right + left) / 2
    da = RADIUS * (right - left) / TRACK
    mid = yaw + da / 2
    chord = ds * (sin(da / 2) / (da / 2) if abs(da) > 1e-8 else 1.)
    x += chord * cos(mid) + OFFSET * (cos(yaw + da) - cos(yaw))
    y += chord * sin(mid) + OFFSET * (sin(yaw + da) - sin(yaw))
    return (x, y, yaw + da), ds, da


def main(args=None):
    """Use wheel measurements for odometry and stop on stale data or a reset."""
    import rclpy
    from geometry_msgs.msg import TransformStamped, TwistStamped
    from nav_msgs.msg import Odometry
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray
    from tf2_ros import TransformBroadcaster

    class DriveWatchdog(Node):
        """Run wheel commands on joint feedback with an independent stop timer."""

        def __init__(self):
            """Subscribe once and start stopped, even before the first clock."""
            super().__init__('drive_watchdog')
            self.pub = self.create_publisher(Float64MultiArray, '/wheel_controller/commands', 1)
            self.odom = self.create_publisher(Odometry, '/odom', 5)
            self.tf = TransformBroadcaster(self)
            self.create_subscription(TwistStamped, '/cmd_vel', self.command, 1)
            self.create_subscription(JointState, '/joint_states', self.feedback,
                                     qos_profile_sensor_data)
            self.pose = (0., 0., 0.)
            self.previous = None
            self.clock_seen = self.encoder_time = 0.
            self.advanced = monotonic()
            self.steady = Clock(clock_type=ClockType.STEADY_TIME)
            self.create_timer(.05, self.check, clock=self.steady)
            self.stop()

        def stop(self):
            """Drop the old request and send zero to both joints."""
            self.stamp = 0.
            self.v = self.w = self.target_v = self.target_w = 0.
            self.pub.publish(Float64MultiArray(data=[0., 0.]))

        def now(self):
            """Track clock progress independently of message arrival."""
            now = self.get_clock().now().nanoseconds / 1e9
            if now < self.clock_seen:
                self.previous = None
                self.pose = (0., 0., 0.)
                self.stop()
            if now != self.clock_seen:
                self.clock_seen, self.advanced = now, monotonic()
            return now

        def command(self, msg):
            """Retain only fresh finite motion requests."""
            stamp = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
            now = self.now()
            v, w = msg.twist.linear.x, msg.twist.angular.z
            if (not isfinite(v) or not isfinite(w) or now <= 0
                    or expired(now, monotonic(), stamp, self.advanced)):
                self.stop()
                return
            self.stamp = stamp
            self.target_v, self.target_w = limit(v, -.35, .50), limit(w, -1., 1.)

        def check(self):
            """Stop even when one of the callback streams disappears."""
            now = self.now()
            if self.stamp and (expired(now, monotonic(), self.stamp, self.advanced)
                               or now - self.encoder_time > .25):
                self.stop()
                self.get_logger().warning('Stale drive input. Stopped.', throttle_duration_sec=2.)

        def feedback(self, msg):
            """Publish odometry and TF from both measured joint increments."""
            now = self.now()
            t = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
            positions = dict(zip(msg.name, msg.position))
            if (not -.10 <= now - t <= .25 or t <= 0.
                    or not all(isfinite(positions.get(k, float('nan'))) for k in WHEELS)):
                self.stop()
                return
            left, right = (positions[k] for k in WHEELS)
            if self.previous is None:
                self.encoder_time, self.previous = t, (left, right)
                return
            dt = t - self.encoder_time
            if dt <= 0.:
                return
            dl, dr = left - self.previous[0], right - self.previous[1]
            self.encoder_time, self.previous = t, (left, right)
            self.pose, ds, da = integrate(self.pose, dl, dr)
            x, y, yaw = self.pose
            odom = Odometry()
            odom.header.frame_id, odom.child_frame_id = 'odom', 'base_footprint'
            odom.header.stamp = msg.header.stamp
            pose = odom.pose.pose
            pose.position.x, pose.position.y = x, y
            pose.orientation.z, pose.orientation.w = sin(yaw / 2), cos(yaw / 2)
            twist = odom.twist.twist
            twist.linear.x, twist.linear.y, twist.angular.z = ds / dt, OFFSET * da / dt, da / dt
            tf = TransformStamped()
            tf.header, tf.child_frame_id = odom.header, odom.child_frame_id
            tf.transform.translation.x, tf.transform.translation.y = x, y
            tf.transform.rotation = pose.orientation
            self.tf.sendTransform(tf)
            self.odom.publish(odom)
            if dt > .25 or expired(now, monotonic(), self.stamp, self.advanced):
                self.stop()
                return
            self.v += limit(self.target_v - self.v, -.50 * dt, .50 * dt)
            self.w += limit(self.target_w - self.w, -1.5 * dt, 1.5 * dt)
            self.pub.publish(Float64MultiArray(data=wheel_rates(self.v, self.w)))

    rclpy.init(args=args)
    node = DriveWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
