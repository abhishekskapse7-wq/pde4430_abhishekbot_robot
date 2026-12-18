"""Bounded stop-and-look search for the large sphere in the assessment arena."""

from collections import deque
from math import atan2, cos, degrees, hypot, sin
from time import monotonic, sleep

import numpy as np

from .approach import approach, to_map
from .large_sphere import LOW_X, RADIUS, find_candidates, low_agrees


class SimDeadline:
    """Limit simulated motion separately from a paused clock or reset."""

    def __init__(self, stamp, seconds, wall):
        self.last = stamp
        self.end = stamp + seconds*1e9
        self.advanced = wall

    def expired(self, stamp, wall):
        if stamp < self.last or stamp >= self.end:
            return True
        if stamp > self.last:
            self.last, self.advanced = stamp, wall
        # Only a clock frozen for 4 real minutes counts as stalled. A one-CPU VM with
        # the Gazebo window open can run 40 times slower than real time.
        return wall-self.advanced > 240.


def choose_view(grid, pose, visited):
    """Prefer fresh, forward views with a clear corridor on the global costmap."""
    x, y, yaw = pose
    info = grid.info
    origin = info.origin.position
    cost = np.asarray(grid.data).reshape(info.height, info.width)
    # A swept disc covers the gripper even during turns, plus a grid margin.
    rr = info.resolution
    half = int(np.ceil(0.37 / rr))
    rows, cols = np.mgrid[-half:half+1, -half:half+1]
    disc = np.hypot(rows, cols) * rr <= 0.37
    rows, cols = rows[disc], cols[disc]
    best = None
    high = -np.inf
    for step in (1.0, 0.7, 1.35):
        for offset in np.arange(24) * np.pi / 12:
            heading = yaw + offset
            u, v = cos(heading), sin(heading)
            gx, gy = x + step*u, y + step*v
            novelty = min(hypot(gx-a, gy-b) for a, b in visited)
            if novelty < 0.55:
                continue
            d = np.linspace(0, step, 1 + int(np.ceil(step / rr)))[:, None]
            ix = np.floor((x + d*u - origin.x) / rr).astype(int) + cols
            iy = np.floor((y + d*v - origin.y) / rr).astype(int) + rows
            if ix.min() < 0 or iy.min() < 0 or ix.max() >= info.width or iy.max() >= info.height:
                continue
            strip = cost[iy, ix]
            if strip.min() < 0 or strip.max() >= 100 or strip[-1].max() >= 99:
                continue
            score = cos(offset) + min(novelty, 1.1) - abs(step-1) - strip.mean()/100
            if score > high:
                best, high = (gx, gy, heading), score
    return best


def stable(frames):
    """Use distinct stationary scans, requiring low-scan support where measurable."""
    hits = [find_candidates(upper) for upper, _ in frames]
    if len(hits) < 5 or any(len(h) != 1 for h in hits):
        return None
    xy = np.array([h[0] for h in hits])
    centre = np.median(xy, axis=0)
    if np.max(np.linalg.norm(xy - centre, axis=1)) > 0.06:
        return None
    votes = sum(low_agrees(low, centre) for _, low in frames)
    x, y = centre
    if hypot(x-LOW_X, y) < 2.95 and abs(atan2(y, x-LOW_X)) < 1.0 and votes < 3:
        return None
    return centre, votes


def main(args=None, mission=None):
    """Use Nav2 for motion and publish a map point only after stopping."""
    import rclpy
    from geometry_msgs.msg import PointStamped, PoseStamped
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import GetState
    from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformListener
    from tf2_py import TransformException

    def stamp(msg):
        """Return a message header stamp in nanoseconds."""
        return Time.from_msg(msg.header.stamp).nanoseconds

    class Search(BasicNavigator):
        """Nav2 navigator that adds both scans, odometry and the costmap."""
        def __init__(self):
            """Create the subscriptions, TF listener and candidate publisher."""
            super().__init__(node_name='sphere_search')
            self.limit = self.declare_parameter('max_moves', 8).value
            self.do_approach = self.declare_parameter('approach', False).value
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            self.grid = self.odom = self.upper = self.lower = None
            self.moving_to_view = False
            self.bt_state = self.create_client(GetState, '/bt_navigator/get_state')
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.target = self.create_publisher(PointStamped, '/large_sphere/map_candidate', qos)
            for topic, kind, key in [
                ('/scan', LaserScan, 'upper'), ('/object_scan', LaserScan, 'lower'),
                ('/odom', Odometry, 'odom'), ('/global_costmap/costmap', OccupancyGrid, 'grid')
            ]:
                self.create_subscription(kind, topic,
                                         lambda msg, k=key: setattr(self, k, msg),
                                         qos if key == 'grid' else qos_profile_sensor_data)

        def now(self):
            """Return the current simulated time in nanoseconds."""
            return self.get_clock().now().nanoseconds

        def wait_for_navigation(self):
            """Block until bt_navigator reports the active lifecycle state."""
            deadline = monotonic() + 180
            while rclpy.ok() and monotonic() < deadline:
                if self.bt_state.wait_for_service(timeout_sec=1.0):
                    future = self.bt_state.call_async(GetState.Request())
                    rclpy.spin_until_future_complete(self, future, timeout_sec=4.0)
                    if future.done() and future.result() is not None:
                        if future.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                            return
                    rclpy.spin_once(self, timeout_sec=0.5)
                    sleep(0.5)
            raise RuntimeError('bt_navigator did not become active within 180 seconds.')

        def ready(self):
            """Check that localisation, Nav2 and every input are fresh."""
            if not self.initial_pose_received or not self.nav_to_pose_client.server_is_ready():
                return False
            now = self.now()
            for msg, frame, age in [(self.grid, 'map', 3.0), (self.odom, 'odom', 0.6),
                                    (self.upper, 'lidar_link', 0.6),
                                    (self.lower, 'object_lidar_link', 0.6)]:
                if msg is None or msg.header.frame_id != frame:
                    return False
                if not -1e8 <= now - stamp(msg) <= age * 1e9:
                    return False
            return now > 0

        def observe(self):
            """Collect still scan pairs and return the pose and any stable match."""
            frames = deque(maxlen=5)
            start = self.now()
            last = last_low = start
            count = 0
            deadline = SimDeadline(start, 20., monotonic())
            while rclpy.ok() and not deadline.expired(self.now(), monotonic()):
                rclpy.spin_once(self, timeout_sec=0.1)
                if not self.ready():
                    continue
                twist = self.odom.twist.twist
                if abs(twist.linear.x) > 0.02 or abs(twist.angular.z) > 0.04:
                    frames.clear()
                    start = self.now()
                    count = 0
                    continue
                upper, low = self.upper, self.lower
                t, s = stamp(upper), stamp(low)
                if min(t, s) < start + 350_000_000 or t <= last or s <= last_low:
                    continue
                if abs(t-s) > 120_000_000:
                    continue
                try:
                    tr = self.buffer.lookup_transform(
                        'map', 'base_footprint', Time.from_msg(upper.header.stamp)).transform
                except TransformException:
                    continue
                p, q = tr.translation, tr.rotation
                pose = p.x, p.y, atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                last, last_low = t, s
                frames.append((upper, low))
                count += 1
                match = stable(frames)
                if match is not None or count >= 12:
                    return pose, match, upper.header.stamp
            raise RuntimeError('No fresh stationary view. Check AMCL, TF, costmap and both scans.')

        def move(self, view):
            """Drive to a viewpoint with Nav2 and stop if any input goes stale."""
            if not self.ready():
                raise RuntimeError('Stale data before navigation. Staying stopped.')
            x, y, yaw = view
            goal = PoseStamped()
            goal.header.frame_id = 'map'
            goal.header.stamp = self.get_clock().now().to_msg()
            goal.pose.position.x, goal.pose.position.y = float(x), float(y)
            goal.pose.orientation.z, goal.pose.orientation.w = sin(yaw/2), cos(yaw/2)
            if not self.goToPose(goal):
                raise RuntimeError('Nav2 rejected the viewpoint.')
            self.moving_to_view = True
            started = self.now()
            # The one-CPU VM drives slowly. Allow 45 s plus 40 s per metre to the goal.
            try:
                here = self.buffer.lookup_transform('map', 'base_footprint', Time()).transform
                distance = hypot(x-here.translation.x, y-here.translation.y)
            except TransformException:
                distance = 3.
            limit = 45.+40.*min(6., distance)
            deadline = SimDeadline(started, limit, monotonic())
            report = monotonic()+12.
            while not self.isTaskComplete():
                if monotonic() >= report:
                    elapsed = (self.now()-started)*1e-9
                    self.info(f'Navigating: {elapsed:.1f} s simulated, '
                              f'odom {self.odom.twist.twist.linear.x:.2f} m/s.')
                    report = monotonic()+12.
                if deadline.expired(self.now(), monotonic()):
                    raise RuntimeError('Viewpoint timed out.')
                if not self.ready():
                    raise RuntimeError('Lost current scan, odometry, costmap or Nav2.')
            self.moving_to_view = False
            if self.getResult() != TaskResult.SUCCEEDED:
                raise RuntimeError('Nav2 did not reach the viewpoint. Stopping the trial.')

        def search(self, on_found=None):
            """Visit viewpoints until the large sphere is found or the limit is hit."""
            self.info('Waiting for localisation, Nav2 and both scans. Keep teleop off.')
            visited = []
            for i in range(self.limit + 1):
                pose, match, when = self.observe()
                visited.append(pose[:2])
                # Face a provisional upper arc to let the narrow lower scanner
                # verify it. Never navigate to or grip an upper-only detection.
                if on_found is not None and (match is None or match[1] < 3):
                    arcs = find_candidates(self.upper)
                    if len(arcs) == 1 and .85 < hypot(*arcs[0]) < 2.95:
                        bearing = atan2(arcs[0][1], arcs[0][0])
                        if abs(bearing) > .88:
                            self.info('Turning to verify the arc with both scans.')
                            self.move((pose[0], pose[1], pose[2]+bearing))
                            pose, match, when = self.observe()
                if match is not None and (on_found is None or match[1] >= 3):
                    centre, votes = match
                    x, y = to_map(pose, centre)
                    point = PointStamped()
                    point.header.frame_id, point.header.stamp = 'map', when
                    point.point.x, point.point.y, point.point.z = float(x), float(y), RADIUS
                    self.target.publish(point)
                    label = 'FOUND' if votes >= 3 else 'PROVISIONAL'
                    self.info(f'{label} large sphere candidate. Moves: {i}. '
                              f'Map x={x:.2f}, y={y:.2f} m. Lower scan agreement {votes}/5. '
                              f'Range {hypot(*centre):.2f} m, bearing '
                              f'{degrees(atan2(centre[1], centre[0])):.1f} deg. Stopped.')
                    if on_found is not None and votes >= 3:
                        return on_found(pose, match)
                    if self.do_approach:
                        approach(self, pose, match)
                    self.info('Holding the map point for RViz. Press Ctrl+C to end the run.')
                    rclpy.spin(self)
                    return 0
                if i == self.limit:
                    break
                view = choose_view(self.grid, pose, visited)
                if view is None:
                    raise RuntimeError('No unvisited clear viewpoint. Stopping.')
                self.info(f'No stable arc. View {i+1}/{self.limit} at '
                          f'({view[0]:.2f}, {view[1]:.2f}) m.')
                self.move(view)
            self.info('Search limit reached without a stable candidate.')
            return 1

    # Let Python handle Ctrl+C so the action client can still cancel its goal.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = Search()
    try:
        node.info('Waiting for Nav2 activation.')
        node.wait_for_navigation()
        if mission is not None:
            return mission(node)
        return node.search()
    except (RuntimeError, KeyboardInterrupt) as exc:
        if rclpy.ok() and not isinstance(exc, KeyboardInterrupt):
            node.error(str(exc))
        if isinstance(exc, KeyboardInterrupt):
            return 0
        return 1
    finally:
        if node.moving_to_view and rclpy.ok():
            node.cancelTask()
        node.destroy_node()
        rclpy.try_shutdown()
