"""Plan a non-contact observation pose using the current global costmap."""

from math import atan2, cos, degrees, hypot, radians, sin

import numpy as np


STANDOFF = 0.95  # 0.30 m sphere radius + 0.245 m robot front + 0.405 m nominal gap
MIN_RANGE = 0.75
MAX_RANGE = 1.15


def to_map(pose, centre):
    """Transform the stationary base-relative centre into the saved map frame."""
    x, y, yaw = pose
    u, v = centre
    return (x + u*cos(yaw) - v*sin(yaw), y + u*sin(yaw) + v*cos(yaw))


def approach_goal(grid, pose, target):
    """Rank near-side poses facing the target. Nav2 plans the actual route."""
    x, y, _ = pose
    tx, ty = target
    if not np.isfinite([x, y, tx, ty]).all() or hypot(tx-x, ty-y) <= MAX_RANGE:
        return None
    info = grid.info
    res = info.resolution
    origin = info.origin.position
    cost = np.asarray(grid.data).reshape(info.height, info.width)
    # Circumscribed radius of the open gripper footprint plus a grid margin.
    radius = 0.37
    n = int(np.ceil(radius / res))
    rows, cols = np.mgrid[-n:n+1, -n:n+1]
    mask = np.hypot(rows, cols) * res <= radius
    rows, cols = rows[mask], cols[mask]
    bearing = atan2(ty-y, tx-x)
    best, lowest = None, float('inf')
    for offset in range(-60, 61, 10):
        yaw = bearing + radians(offset)
        gx, gy = tx - STANDOFF*cos(yaw), ty - STANDOFF*sin(yaw)
        distance = hypot(gx-x, gy-y)
        t = np.linspace(0, 1, 1 + int(np.ceil(distance / (res/2))))[:, None]
        # A pillar can obstruct the straight line. Also sample corridors bending
        # to either side. These are clearance estimates, never drive commands.
        for bend in (0, -0.4, 0.4):
            lateral = 4*t*(1-t)*bend / distance
            px = x + t*(gx-x) - lateral*(gy-y)
            py = y + t*(gy-y) + lateral*(gx-x)
            if np.hypot(px-tx, py-ty).min() < MIN_RANGE:
                continue
            cx = np.floor((px - origin.x) / res).astype(int)
            cy = np.floor((py - origin.y) / res).astype(int)
            ix, iy = cx + cols, cy + rows
            if (ix.min() < 0 or iy.min() < 0
                    or ix.max() >= info.width or iy.max() >= info.height):
                continue
            strip = cost[iy, ix]
            # 100 is occupied, 99 is inscribed inflation, -1 is unknown.
            if strip.min() < 0 or strip.max() >= 100 or cost[cy, cx].max() >= 99:
                continue
            if strip[-1].max() >= 99:
                continue
            score = distance + abs(bend) + cost[cy, cx].max()/100 + strip.mean()/100
            if score < lowest:
                lowest, best = score, (gx, gy, yaw)
    return best


def check_arrival(target, measured, match):
    """Require fresh, consistent observations of the same stationary object."""
    if match is None or match[1] < 3:
        raise RuntimeError('Stopped. Could not confirm the target with both scans.')
    centre, votes = match
    distance = hypot(*centre)
    angle = degrees(atan2(centre[1], centre[0]))
    shift = hypot(measured[0]-target[0], measured[1]-target[1])
    report = (f'Range {distance:.2f} m, bearing {angle:.1f} deg, '
              f'map shift {shift:.2f} m, lower scan agreement {votes}/5.')
    if not (MIN_RANGE <= distance <= MAX_RANGE and abs(angle) <= 25 and shift <= 0.20):
        raise RuntimeError('Stopped outside approach tolerances. ' + report)
    return report


def approach(nav, pose, match):
    """Send at most one approach goal, then reassess from a standstill."""
    if match is None or match[1] < 3:
        raise RuntimeError('Provisional candidate. No approach without lower scan support.')
    # Only the current stationary LiDAR fit supplies the target.
    target = to_map(pose, match[0])
    if hypot(*match[0]) > MAX_RANGE:
        goal = approach_goal(nav.grid, pose, target)
        if goal is None:
            raise RuntimeError('No clear approach corridor on the costmap. Staying stopped.')
        nav.info(f'APPROACH goal in map: x={goal[0]:.2f}, y={goal[1]:.2f} m. '
                 f'Aiming for {STANDOFF:.2f} m from the centre.')
        nav.move(goal)
    else:
        nav.info('Already near the candidate. Checking again without moving.')
    final_pose, final_match, _ = nav.observe()
    measured = to_map(final_pose, final_match[0]) if final_match else None
    report = check_arrival(target, measured, final_match)
    nav.info('APPROACH VERIFIED. ' + report + ' Stopped. Gripper unchanged.')
