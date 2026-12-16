"""Give Nav2 a payload-aware scan. Leave the detector's raw scans untouched."""


def main(args=None):
    """Run the payload filter that feeds Nav2 the /carry scans."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState, LaserScan
    from .blue_delivery import fork_loaded, sphere_returns
    from .small_objects import grip_ok, payload_mask
    from .large_sphere import MAIN_X, LOW_X

    class Filter(Node):
        """ROS node that hides a confirmed load from the navigation scans."""
        def __init__(self):
            """Republish /scan and /object_scan on /carry topics."""
            super().__init__('payload_scan')
            self.held = None
            self.blue = False
            self.create_subscription(JointState, '/joint_states', self.joint,
                                     qos_profile_sensor_data)
            for topic, offset in [('/scan', MAIN_X), ('/object_scan', LOW_X)]:
                out = self.create_publisher(LaserScan, '/carry'+topic, 5)
                self.create_subscription(LaserScan, topic,
                                         lambda m, x=offset, p=out: self.scan(m, x, p),
                                         qos_profile_sensor_data)

        def joint(self, msg):
            """Mark the load as held while both jaws grip and the lift is raised."""
            pos = dict(zip(msg.name, msg.position))
            self.blue = fork_loaded(pos)
            if self.blue:
                self.held = self.get_clock().now().nanoseconds
            elif (grip_ok([pos.get(f'{side}_finger_joint', 0.) for side in ('left', 'right')])
                    and pos.get('gripper_lift_joint', 0.) > .010):
                self.held = self.get_clock().now().nanoseconds
            else:
                self.held = None

        def scan(self, msg, offset, pub):
            """Blank the returns that hit the held load, then republish the scan."""
            if self.held is not None and 0 <= self.get_clock().now().nanoseconds-self.held < 350e6:
                mask = sphere_returns if self.blue else payload_mask
                for i in mask(msg, offset).nonzero()[0]:
                    msg.ranges[int(i)] = float('nan')
            pub.publish(msg)

    rclpy.init(args=args)
    node = Filter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
