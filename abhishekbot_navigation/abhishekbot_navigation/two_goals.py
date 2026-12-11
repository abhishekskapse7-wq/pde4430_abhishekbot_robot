"""Drive AbhishekBot to two clear points on the saved assessment map."""

from time import monotonic

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


# Metres in the assessment map frame. Both goals face along positive x.
GOALS = [(0.8, 0.0), (1.8, 0.2)]


def run_trial(nav):
    """Use the existing AMCL estimate and advance only after a successful goal."""
    nav.info('Waiting for localization. Check 2D Pose Estimate in RViz.')
    deadline = monotonic() + 45.0
    while not nav.initial_pose_received:
        if monotonic() >= deadline:
            nav.error('No AMCL pose received. Set the pose in RViz and retry.')
            return 1
        rclpy.spin_once(nav, timeout_sec=0.2)

    nav.waitUntilNav2Active()
    for number, (x, y) in enumerate(GOALS, start=1):
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = nav.get_clock().now().to_msg()
        goal.pose.position.x = x
        goal.pose.position.y = y
        goal.pose.orientation.w = 1.0

        nav.info(f'Sending goal {number} of {len(GOALS)} at ({x}, {y})')
        if not nav.goToPose(goal):
            nav.error(f'Goal {number} was rejected. Ending trial.')
            return 1
        while not nav.isTaskComplete():
            feedback = nav.getFeedback()
            if feedback is not None:
                nav.get_logger().info(
                    f'Goal {number}: {feedback.distance_remaining:.2f} m remaining',
                    throttle_duration_sec=5.0,
                )
        result = nav.getResult()
        nav.info(f'Goal {number}: {result.name}')
        if result != TaskResult.SUCCEEDED:
            return 1
    return 0


def main():
    """Run the waypoint trial without shutting down the shared Nav2 servers."""
    rclpy.init()
    navigator = BasicNavigator()
    try:
        return run_trial(navigator)
    finally:
        navigator.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())

