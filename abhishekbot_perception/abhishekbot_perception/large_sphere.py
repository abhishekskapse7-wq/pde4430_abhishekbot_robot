"""Stationary, robot-relative large sphere detection for AbhishekBot."""

from math import atan2, degrees, hypot, sqrt

import numpy as np


# Fixed transforms in pde4430_mobile_robot.urdf.xacro. Both beams face forward.
MAIN_X, MAIN_Z = -0.095, 0.260
LOW_X, LOW_Z = 0.083, 0.040
RADIUS = 0.300


def section_radius(z):
    """Radius of the horizontal slice through a sphere resting on the floor."""
    return sqrt(RADIUS**2 - (RADIUS - z)**2)


def points(scan, offset):
    """Use the scan's own angular spacing. Keep gaps as NaNs for segmentation."""
    r = np.asarray(scan.ranges, dtype=float)
    a = scan.angle_min + np.arange(r.size) * scan.angle_increment
    r = np.where(np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max),
                 r, np.nan)
    return np.column_stack((offset + r * np.cos(a), r * np.sin(a)))


def clusters(scan):
    """Split neighbouring rays at range discontinuities and join the rear seam."""
    xy = points(scan, MAIN_X)
    if len(xy) < 9:
        return
    gaps = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    groups = np.split(xy, np.flatnonzero(~(gaps < 0.12)) + 1)
    full_circle = len(xy) * abs(scan.angle_increment) >= 2 * np.pi - 0.02
    if (full_circle and len(groups) > 1
            and np.linalg.norm(xy[0] - xy[-1]) < 0.12):
        groups[0] = np.vstack((groups[-1], groups[0]))
        groups.pop()
    for group in groups:
        if len(group) >= 9 and np.isfinite(group).all():
            yield group


def find_candidates(scan):
    """Fit each arc, rejecting flat walls, smaller pillars and short fragments."""
    hits = []
    for xy in clusters(scan):
        width = np.linalg.norm(xy[0] - xy[-1])
        if not 0.32 <= width <= 0.63:
            continue
        # Solve 2*x*cx + 2*y*cy + k = x*x + y*y in a local frame.
        mean = xy.mean(axis=0)
        rel = xy - mean
        design = np.column_stack((2 * rel, np.ones(len(rel))))
        fit, _, rank, _ = np.linalg.lstsq(design, (rel**2).sum(axis=1), rcond=None)
        centre = mean + fit[:2]
        radii = np.linalg.norm(xy - centre, axis=1)
        if rank < 3 or abs(radii.mean() - section_radius(MAIN_Z)) > 0.023:
            continue
        if radii.std() > 0.009:
            continue
        # The front of a convex target is closer to the scanner than its centre.
        origin = np.array([MAIN_X, 0.0])
        if np.linalg.norm(mean - origin) >= np.linalg.norm(centre - origin):
            continue
        hits.append(centre)
    return hits


def low_agrees(scan, centre):
    """Seek a second, smaller arc around the same centre in the low scan."""
    xy = points(scan, LOW_X)
    error = np.abs(np.linalg.norm(xy - centre, axis=1) - section_radius(LOW_Z))
    good = np.flatnonzero(error < 0.024)
    for run in np.split(good, np.flatnonzero(np.diff(good) > 1) + 1):
        if len(run) >= 4 and np.linalg.norm(xy[run[0]] - xy[run[-1]]) >= 0.09:
            return True
    return False


def main(args=None):
    """Publish a single clear candidate, never velocity or navigation commands."""
    import rclpy
    from geometry_msgs.msg import PointStamped
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan

    class Detector(Node):
        """ROS node that reports the large sphere seen by both LiDARs."""
        def __init__(self):
            """Subscribe to both scans and create the candidate publisher."""
            super().__init__('large_sphere_detector')
            self.low = None
            self.out = self.create_publisher(PointStamped, '/large_sphere/candidate', 5)
            self.create_subscription(LaserScan, '/object_scan', self.lower,
                                     qos_profile_sensor_data)
            self.create_subscription(LaserScan, '/scan', self.upper,
                                     qos_profile_sensor_data)
            self.get_logger().info('Waiting for /scan. Keep the robot still for this trial.')

        def lower(self, msg):
            """Keep the latest lower scan for the agreement check."""
            if msg.header.frame_id == 'object_lidar_link':
                self.low = msg

        def upper(self, msg):
            """Look for one sphere arc in the upper scan and publish its centre."""
            if msg.header.frame_id != 'lidar_link':
                self.get_logger().warning('Expected lidar_link on /scan',
                                          throttle_duration_sec=3.0)
                return
            hits = find_candidates(msg)
            if len(hits) != 1:
                self.get_logger().info(
                    f'{len(hits)} matching arcs. Waiting for one clear candidate.',
                    throttle_duration_sec=3.0)
                return
            centre = hits[0]
            low = self.low
            evidence = 'main only'
            if low is not None:
                dt = Time.from_msg(msg.header.stamp) - Time.from_msg(low.header.stamp)
                if abs(dt.nanoseconds) <= 120_000_000 and low_agrees(low, centre):
                    evidence = 'both scans agree'
            p = PointStamped()
            p.header.stamp = msg.header.stamp
            p.header.frame_id = 'base_footprint'
            p.point.x, p.point.y = map(float, centre)
            p.point.z = RADIUS
            self.out.publish(p)
            x, y = centre
            self.get_logger().info(
                f'Large sphere candidate ({evidence}) x={x:.2f} m, y={y:.2f} m, '
                f'range={hypot(x, y):.2f} m, bearing={degrees(atan2(y, x)):.1f} deg',
                throttle_duration_sec=2.0)

    rclpy.init(args=args)
    node = Detector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
