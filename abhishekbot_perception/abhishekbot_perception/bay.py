"""Find an isolated three-wall loading bay in a LiDAR occupancy grid."""

from dataclasses import dataclass
from math import atan2, cos, degrees, pi, sin

import numpy as np


@dataclass
class Opening:
    """Midpoint of the entrance and inward heading in the map frame."""

    x: float
    y: float
    yaw: float
    width: float
    depth: float


def components(occupied):
    """Group wall cells using eight neighbours, including diagonal walls."""
    pending = set(zip(*np.nonzero(occupied)))
    while pending:
        stack = [pending.pop()]
        cells = []
        while stack:
            row, col = stack.pop()
            cells.append((col, row))
            for r in range(row-1, row+2):
                for c in range(col-1, col+2):
                    if (r, c) in pending:
                        pending.remove((r, c))
                        stack.append((r, c))
        yield np.asarray(cells, dtype=float)


def covered(samples, length):
    """Fraction of the wall length occupied in roughly 10 cm intervals."""
    bins = max(6, int(length / 0.10))
    counts, _ = np.histogram(samples, bins=bins, range=(0, length))
    return np.count_nonzero(counts) / bins


def fit_walls(points, res):
    """Fit a rotated rectangle, then check all four possible opening sides."""
    # Search orientations modulo 90 degrees. No assumption about arena axes.
    angles = np.deg2rad(np.arange(90))
    axes = np.stack((np.cos(angles), np.sin(angles)))
    a = points @ axes
    b = points @ np.stack((-axes[1], axes[0]))
    angle = angles[np.argmin(np.ptp(a, axis=0)*np.ptp(b, axis=0))]
    for turn in range(4):
        theta = angle + turn*pi/2
        forward = np.array([cos(theta), sin(theta)])
        left = np.array([-sin(theta), cos(theta)])
        u, v = points @ forward, points @ left
        front, side = u.min(), v.min()
        u, v = u-front, v-side
        depth, span = u.max(), v.max()
        # Broad physical size bounds exclude perimeter walls and round posts.
        if not (0.8 <= depth <= 1.9 and 0.85 <= span <= 1.8):
            continue
        band = 0.16
        lower, upper, back = v < band, v > span-band, u > depth-band
        if (covered(u[lower], depth) < 0.85 or covered(u[upper], depth) < 0.85
                or covered(v[back], span) < 0.85):
            continue
        if np.any(~(lower | upper | back)):
            continue
        # Estimate the two inner wall faces away from the rear corners.
        if not (np.any(lower & ~back) and np.any(upper & ~back)):
            continue
        lo = np.percentile(v[lower & ~back], 95)
        hi = np.percentile(v[upper & ~back], 5)
        width = hi-lo-res
        tips = u[lower].min(), u[upper].min()
        if width < 0.75 or abs(tips[0]-tips[1]) > 0.13:
            continue
        mouth = (front + sum(tips)/2 - res/2)*forward + (side + (lo+hi)/2)*left
        yield mouth, forward, left, width, depth


def find_bays(grid):
    """Return candidates only where the map shows a clear mouth and interior."""
    info = grid.info
    res = info.resolution
    data = np.asarray(grid.data).reshape(info.height, info.width)
    origin = info.origin.position
    q = info.origin.orientation
    yaw = atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    found = []
    for cells in components(data >= 65):
        extent = np.ptp(cells, axis=0)*res
        if len(cells)*res < 2 or extent.max() > 2.7 or extent.min() < 0.7:
            continue
        for mid, unit, left, width, depth in fit_walls((cells+0.5)*res, res):
            # Check free space from just outside the opening to the back wall.
            # Unknown cells are not evidence of an opening.
            u = np.arange(-0.30, depth-0.20, res/2)[:, None, None]
            v = np.arange(-width/2+0.08, width/2-0.08, res/2)[:, None]
            samples = np.floor((mid + u*unit + v*left) / res).astype(int)
            x, y = samples[..., 0], samples[..., 1]
            if x.min() < 0 or x.max() >= info.width or y.min() < 0 or y.max() >= info.height:
                continue
            zone = data[y, x]
            if np.any((zone < 0) | (zone > 25)):
                continue
            heading = yaw + atan2(unit[1], unit[0])
            found.append(Opening(
                origin.x + mid[0]*cos(yaw) - mid[1]*sin(yaw),
                origin.y + mid[0]*sin(yaw) + mid[1]*cos(yaw),
                atan2(sin(heading), cos(heading)), width, depth))
    return found


def main(args=None):
    """Publish a pose for RViz only when one opening passes all checks."""
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import OccupancyGrid
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile

    class BayDetector(Node):
        """ROS node that turns the saved map into one bay entrance pose."""
        def __init__(self):
            """Subscribe to the latched map and wait for the first grid."""
            super().__init__('bay_detector')
            self.qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.output = None
            self.create_subscription(OccupancyGrid, '/map', self.detect, self.qos)
            self.get_logger().info('Waiting for the occupancy grid on /map.')

        def detect(self, msg):
            """Publish the entrance pose when exactly one clear bay is found."""
            matches = find_bays(msg) if msg.header.frame_id == 'map' else []
            if len(matches) != 1:
                if self.output is not None:
                    self.destroy_publisher(self.output)
                    self.output = None
                self.get_logger().warning(
                    f'{len(matches)} clear bay candidates in map frame. No pose published.')
                return
            bay = matches[0]
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x, pose.pose.position.y = float(bay.x), float(bay.y)
            pose.pose.orientation.z = sin(bay.yaw/2)
            pose.pose.orientation.w = cos(bay.yaw/2)
            if self.output is None:
                self.output = self.create_publisher(PoseStamped, '/loading_bay/entrance', self.qos)
            self.output.publish(pose)
            self.get_logger().info(
                f'BAY DETECTED. Opening width {bay.width:.2f} m. '
                f'Inward heading {degrees(bay.yaw):.1f} deg. '
                'Published /loading_bay/entrance. No motion requested.')

    rclpy.init(args=args)
    node = BayDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
