"""Pure numeric helpers for the data logger: no ROS imports, so they unit test alone."""

import math

import numpy as np

NAN = float('nan')


def yaw_from_quaternion(x, y, z, w):
    """Heading of a quaternion, in (-pi, pi]."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def particle_spread(xs, ys, yaws, weights):
    """Weighted spread of a particle cloud.

    Weights are normalised here; if they are all zero or invalid the cloud is
    treated as uniformly weighted. Yaw statistics are circular: the mean is the
    direction of the mean unit vector and std_yaw = sqrt(-2 ln R), R being that
    vector's length, which matches the ordinary std for a tight cloud and does
    not break at the +-pi wrap.

    Returns a dict with:
      n, neff (effective sample size 1/sum(w^2)), wmax (largest normalised weight),
      x, y, yaw (weighted mean), std_x, std_y, std_yaw, cov_xy,
      sigma_major, sigma_minor (1-sigma axes of the xy covariance ellipse),
      ellipse_angle (major axis heading), spread (sqrt(var_x + var_y), the rms
      distance of the particles from the mean).
    """
    xs = np.asarray(xs, dtype=float)
    ys = np.asarray(ys, dtype=float)
    yaws = np.asarray(yaws, dtype=float)
    n = int(xs.size)
    if n == 0:
        return {'n': 0}

    w = np.asarray(weights, dtype=float)
    total = float(w.sum()) if w.size == n else NAN
    if not math.isfinite(total) or total <= 0.0:
        w = np.full(n, 1.0 / n)
    else:
        w = w / total

    mx = float(w @ xs)
    my = float(w @ ys)
    dx = xs - mx
    dy = ys - my
    var_x = float(w @ (dx * dx))
    var_y = float(w @ (dy * dy))
    cov_xy = float(w @ (dx * dy))

    c = float(w @ np.cos(yaws))
    s = float(w @ np.sin(yaws))
    r = min(math.hypot(c, s), 1.0)
    std_yaw = math.sqrt(-2.0 * math.log(r)) if r > 1e-12 else math.inf

    half_trace = 0.5 * (var_x + var_y)
    disc = math.sqrt(max((0.5 * (var_x - var_y)) ** 2 + cov_xy ** 2, 0.0))

    return {
        'n': n,
        'neff': float(1.0 / (w @ w)),
        'wmax': float(w.max()),
        'x': mx,
        'y': my,
        'yaw': math.atan2(s, c),
        'std_x': math.sqrt(max(var_x, 0.0)),
        'std_y': math.sqrt(max(var_y, 0.0)),
        'std_yaw': std_yaw,
        'cov_xy': cov_xy,
        'sigma_major': math.sqrt(max(half_trace + disc, 0.0)),
        'sigma_minor': math.sqrt(max(half_trace - disc, 0.0)),
        'ellipse_angle': 0.5 * math.atan2(2.0 * cov_xy, var_x - var_y),
        'spread': math.sqrt(max(var_x + var_y, 0.0)),
    }


def pose_covariance_stats(cov):
    """Standard deviations out of a row-major 6x6 pose covariance (x, y, z, roll, pitch, yaw)."""
    def root(v):
        return math.sqrt(v) if v >= 0.0 else NAN

    return {
        'std_x': root(cov[0]),
        'std_y': root(cov[7]),
        'std_yaw': root(cov[35]),
        'cov_xy': float(cov[1]),
    }


def path_length(px, py):
    """Length of a polyline."""
    px = np.asarray(px, dtype=float)
    py = np.asarray(py, dtype=float)
    if px.size < 2:
        return 0.0
    return float(np.hypot(np.diff(px), np.diff(py)).sum())


def path_tracking_errors(px, py, x, y):
    """Signed cross-track error to a polyline and the distance to its last point.

    The cross-track error is the distance from (x, y) to the closest point of
    the path, positive when the point lies to the LEFT of the path direction.
    Returns (nan, nan) for an empty path.
    """
    px = np.asarray(px, dtype=float)
    py = np.asarray(py, dtype=float)
    if px.size == 0:
        return NAN, NAN

    dist_to_end = math.hypot(x - px[-1], y - py[-1])
    if px.size == 1:
        return math.hypot(x - px[0], y - py[0]), dist_to_end

    ax, ay = px[:-1], py[:-1]
    abx, aby = np.diff(px), np.diff(py)
    apx, apy = x - ax, y - ay
    seg_len2 = abx * abx + aby * aby

    with np.errstate(divide='ignore', invalid='ignore'):
        t = np.where(seg_len2 > 0.0, (apx * abx + apy * aby) / seg_len2, 0.0)
    t = np.clip(t, 0.0, 1.0)

    dist = np.hypot(apx - t * abx, apy - t * aby)
    i = int(np.argmin(dist))
    cross = abx[i] * apy[i] - aby[i] * apx[i]
    sign = -1.0 if cross < 0.0 else 1.0
    return sign * float(dist[i]), dist_to_end
