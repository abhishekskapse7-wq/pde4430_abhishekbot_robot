"""Start the navigation servers only after localisation has a live TF tree."""

from time import monotonic


def main(args=None):
    """Wait without moving the robot or publishing an artificial transform."""
    import rclpy
    from rclpy.node import Node
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener
    from tf2_py import TransformException

    rclpy.init(args=args)
    node = Node('wait_for_map')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    deadline = monotonic() + 100
    report = 0
    previous = None
    try:
        while rclpy.ok() and monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = node.get_clock().now().nanoseconds
            try:
                tf = buffer.lookup_transform('map', 'base_footprint', Time())
                stamp = Time.from_msg(tf.header.stamp).nanoseconds
                if now > 0 and abs(now - stamp) < 1e9:
                    if previous is not None and stamp > previous:
                        node.get_logger().info('Live map to base transform. Starting navigation.')
                        return 0
                    previous = stamp
                reason = 'waiting for a new transform timestamp'
            except TransformException as exc:
                reason = str(exc)
            if monotonic() > report:
                node.get_logger().info(f'Waiting for localisation: {reason}')
                report = monotonic() + 10
        node.get_logger().error('Localisation did not become ready within 100 seconds.')
        return 1
    except KeyboardInterrupt:
        return 1
    finally:
        del listener
        node.destroy_node()
        rclpy.try_shutdown()
