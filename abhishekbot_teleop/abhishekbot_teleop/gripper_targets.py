"""Translate the keyboard and pickup targets into effort-controlled trajectories."""

from math import ceil, isfinite


def plan(lift, previous, target):
    """Return the joint order, travel time in nanoseconds and gravity compensation."""
    if not isfinite(target) or not 0.0 <= target <= 0.12:
        raise ValueError('Target outside the 0 to 0.12 m travel range.')
    if lift:
        names = ['gripper_lift_joint']
        # Same unloaded carriage weight as the original Gazebo lift controller.
        efforts = [11.783980495]
        limit = 0.10
    else:
        names = ['left_finger_joint', 'right_finger_joint']
        efforts = [0.0, 0.0]
        limit = 0.12
    return names, ceil(max(0.04, abs(target - previous) / limit) * 1e9), efforts


def main(args=None):
    """Preserve the two existing Float64 topics for both mission and keyboard."""
    import rclpy
    from rclpy.duration import Duration
    from rclpy.node import Node
    from std_msgs.msg import Float64
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    rclpy.init(args=args)
    node = Node('gripper_targets')
    previous = {False: 0.0, True: 0.0}

    def connect(lift, source, controller):
        """Link one Float64 target topic to one trajectory controller."""
        pub = node.create_publisher(JointTrajectory, controller + '/joint_trajectory', 1)

        def command(msg):
            """Convert a target in metres into a single-point trajectory."""
            try:
                names, duration, effort = plan(lift, previous[lift], msg.data)
            except ValueError as exc:
                node.get_logger().warning(str(exc))
                return
            if not pub.get_subscription_count():
                node.get_logger().warning(controller + ' unavailable. Retry the command.')
                return
            point = JointTrajectoryPoint(
                positions=[msg.data] * len(names), effort=effort,
                time_from_start=Duration(nanoseconds=duration).to_msg())
            pub.publish(JointTrajectory(joint_names=names, points=[point]))
            previous[lift] = msg.data

        node.create_subscription(Float64, source, command, 1)

    connect(False, '/gripper/position_cmd', '/jaw_controller')
    connect(True, '/gripper/lift_cmd', '/lift_controller')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
