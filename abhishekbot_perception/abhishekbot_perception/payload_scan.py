"""Give Nav2 a payload-aware scan. Leave the detector's raw scans untouched."""


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState, LaserScan
    from .small_objects import grip_ok, payload_mask
    from .large_sphere import MAIN_X, LOW_X

    class Filter(Node):
        def __init__(self):
            super().__init__('payload_scan')
            self.held = None
            self.create_subscription(JointState, '/joint_states', self.joint,
                                     qos_profile_sensor_data)
            for topic, offset in [('/scan', MAIN_X), ('/object_scan', LOW_X)]:
                out = self.create_publisher(LaserScan, '/carry'+topic, 5)
                self.create_subscription(LaserScan, topic,
                                         lambda m, x=offset, p=out: self.scan(m, x, p),
                                         qos_profile_sensor_data)

        def joint(self, msg):
            pos = dict(zip(msg.name, msg.position))
            if (grip_ok([pos.get(f'{side}_finger_joint', 0.) for side in ('left', 'right')])
                    and pos.get('gripper_lift_joint', 0.) > .010):
                self.held = self.get_clock().now().nanoseconds
            else:
                self.held = None

        def scan(self, msg, offset, pub):
            if self.held is not None and 0 <= self.get_clock().now().nanoseconds-self.held < 350e6:
                for i in payload_mask(msg, offset).nonzero()[0]:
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
