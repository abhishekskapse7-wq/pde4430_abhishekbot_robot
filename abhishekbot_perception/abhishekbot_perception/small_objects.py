"""Classify two 20 cm objects by cross section and the empty-arena SLAM map."""

from math import atan2, hypot

import numpy as np

from .large_sphere import LOW_X, MAIN_X, points


def arcs(scan, offset, radius):
    """Fit the known radius to each isolated convex arc in the scan."""
    xy = points(scan, offset)
    valid = np.flatnonzero(np.isfinite(xy).all(axis=1))
    gaps = (np.diff(valid) != 1) | (np.linalg.norm(np.diff(xy[valid], axis=0), axis=1) > .07)
    for indices in np.split(valid, np.flatnonzero(gaps)+1):
        if len(indices) < 5:
            continue
        p = xy[indices]
        span = np.linalg.norm(p[-1]-p[0])
        if not .82*radius <= span <= 2.12*radius:
            continue
        origin = np.array([offset, 0.])
        front = p[np.argmin(np.linalg.norm(p-origin, axis=1))]
        centre = front + radius*(front-origin)/np.linalg.norm(front-origin)
        for _ in range(5):
            diff = centre-p
            r = np.linalg.norm(diff, axis=1)
            if r.min() < 1e-6:
                break
            centre += np.linalg.lstsq(diff/r[:, None], radius-r, rcond=None)[0]
        error = np.abs(np.linalg.norm(p-centre, axis=1)-radius)
        if error.mean() < .0045 and error.max() < .014:
            yield centre


def candidates(upper, low, kind):
    """At z=4 cm the sphere cuts an 8 cm radius arc. At 26 cm it is absent."""
    cylinder = kind == 'cylinder'
    high = points(upper, MAIN_X)
    posts = list(arcs(upper, MAIN_X, .10)) if cylinder else []
    for centre in arcs(low, LOW_X, .10 if cylinder else .08):
        if centre[0] <= LOW_X:
            continue
        if cylinder:
            if any(np.linalg.norm(centre-p) < .026 for p in posts):
                yield centre
        else:
            # Demand upper rays through the centre that pass beyond the ball.
            x, y = centre-[MAIN_X, 0.]
            d = hypot(x, y)
            a = upper.angle_min+np.arange(len(upper.ranges))*upper.angle_increment
            rays = np.asarray(upper.ranges)[abs(a-atan2(y, x)) < .055/d]
            if (len(rays) >= 3 and np.all(rays > d+.10)
                    and not np.any(np.linalg.norm(high-centre, axis=1) < .13)):
                yield centre


def clear_area(grid, xy, radius, static=True):
    """Reject mapped pillars, walls and unobserved locations."""
    i = grid.info
    origin = i.origin.position
    q = i.origin.orientation
    a = 2*atan2(q.z, q.w)
    x, y = np.array(xy)-[origin.x, origin.y]
    cx, cy = np.floor(np.array([x*np.cos(a)+y*np.sin(a),
                                y*np.cos(a)-x*np.sin(a)])/i.resolution).astype(int)
    n = int(np.ceil(radius/i.resolution))
    if cx < n or cy < n or cx+n >= i.width or cy+n >= i.height:
        return False
    z = np.asarray(grid.data).reshape(i.height, i.width)[cy-n:cy+n+1, cx-n:cx+n+1]
    dy, dx = np.mgrid[-n:n+1, -n:n+1]
    z = z[np.hypot(dx, dy)*i.resolution <= radius]
    return z.min() >= 0 and z.max() < (26 if static else 100)


def grip_ok(joints):
    """Both jaws should stop around 30 mm inward when holding a 20 cm item."""
    a, b = joints[:2]
    return .020 < a < .041 and .020 < b < .041 and abs(a+b-.060) < .009


def payload_mask(scan, offset):
    """Only exclude returns within the carried item's physical envelope."""
    xy = points(scan, offset)
    return np.linalg.norm(xy-[.217, 0.], axis=1) < .126
