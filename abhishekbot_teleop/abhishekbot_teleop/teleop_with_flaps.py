"""Drive the assessment robot and control both front jaws from one Ubuntu terminal."""

import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Float64


DRIVE_KEYS = {
    "i": (0.40, 0.0),
    ",": (-0.30, 0.0),
    "j": (0.0, 0.6),
    "l": (0.0, -0.6),
}
JAW_TARGETS = {"o": 0.0, "c": 0.12}  # Travel in metres, inward from fully open.


def main():
    """Drive with the keyboard and stop the robot when the session ends."""
    if not sys.stdin.isatty():
        sys.exit("Run this script in an interactive Ubuntu terminal.")
    rclpy.init()
    node = rclpy.create_node("teleop_with_flaps")
    drive = node.create_publisher(TwistStamped, "/cmd_vel", 10)
    jaws = node.create_publisher(Float64, "/gripper/position_cmd", 10)

    def send_velocity(linear, angular):
        """Publish one stamped velocity command."""
        cmd = TwistStamped()
        cmd.header.stamp = node.get_clock().now().to_msg()
        cmd.twist.linear.x = linear
        cmd.twist.angular.z = angular
        drive.publish(cmd)

    keyboard = sys.stdin.fileno()
    original = termios.tcgetattr(keyboard)
    velocity = (0.0, 0.0)
    last_drive = 0.0
    print("Hold i/forward, comma/reverse, j/left, l/right. k stops.")
    print("o opens both jaws, c closes them. q quits.")
    try:
        tty.setcbreak(keyboard)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            ready, _, _ = select.select([keyboard], [], [], 0.05)
            if ready:
                key = sys.stdin.read(1).lower()
                if key == "q":
                    break
                velocity = DRIVE_KEYS.get(key, (0.0, 0.0))
                last_drive = time.monotonic()
                if key in JAW_TARGETS:
                    if jaws.get_subscription_count() == 0:
                        print("No ROS subscriber for the jaws yet. "
                              "Check gripper_targets and press the key again.")
                    else:
                        jaws.publish(Float64(data=JAW_TARGETS[key]))
            if time.monotonic() - last_drive > 0.6:
                velocity = (0.0, 0.0)
            send_velocity(*velocity)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(keyboard, termios.TCSADRAIN, original)
        if rclpy.ok():
            send_velocity(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
