"""Stop the simulated base when its source stops sending fresh commands."""

from math import isfinite
from time import monotonic


def expired(sim, wall, stamp, received):
    """Use a simulation limit and a wall time fallback for paused clocks."""
    return (stamp <= 0 or not -0.10 <= sim - stamp <= 0.35
            or wall - received >= 3.0)


def main(args=None):
    """Forward fresh commands once and repeat zeros during silence."""
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.time import Time

    class DriveWatchdog(Node):
        """ROS node that sits between /cmd_vel and the drive controller."""
        def __init__(self):
            """Connect /cmd_vel to /drive/guarded_cmd_vel and start the timer."""
            super().__init__('drive_watchdog')
            self.pub = self.create_publisher(TwistStamped, '/drive/guarded_cmd_vel', 1)
            self.stamp = self.received = 0.0
            self.moving = False
            self.create_subscription(TwistStamped, '/cmd_vel', self.command, 1)
            self.steady = Clock(clock_type=ClockType.STEADY_TIME)
            self.create_timer(0.1, self.check, clock=self.steady)

        def stop(self):
            """Publish a zero velocity to the drive controller."""
            zero = TwistStamped()
            zero.header.stamp = self.get_clock().now().to_msg()
            self.pub.publish(zero)
            self.moving = False

        def command(self, msg):
            """Forward a fresh, finite velocity command or stop on a bad one."""
            stamp = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
            now = self.get_clock().now().nanoseconds / 1e9
            wall = monotonic()
            x, z = msg.twist.linear.x, msg.twist.angular.z
            if not (isfinite(x) and isfinite(z)) or (x == 0 and z == 0):
                self.stop()
                return
            if now <= 0 or expired(now, wall, stamp, wall):
                self.stop()
                self.get_logger().warning('Rejected stale velocity.', throttle_duration_sec=2.0)
                return
            self.stamp, self.received = stamp, wall
            self.moving = True
            self.pub.publish(msg)

        def check(self):
            """Send zero velocity when commands stop arriving."""
            now = self.get_clock().now().nanoseconds / 1e9
            if self.moving and expired(now, monotonic(), self.stamp, self.received):
                self.stop()
                self.get_logger().warning('Velocity timed out. Sent a zero command.')
            elif not self.moving:
                self.stop()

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
