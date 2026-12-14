"""Vehicle model identification from wheels.csv and tf.csv.

Three layers, each answering a question the controller or the odometry needs:

1. Wheel actuators (setpoint sent to the MCU -> measured wheel speed):
   - a first order plus dead time model, K e^{-theta s} / (tau s + 1), the
     standard model for designing a loop around the motors;
   - the exact model agv_forward_controller uses for its odometry (breakaway
     dead band + asymmetric first order lag), so its motor_* parameters can be
     set from data;
   - start-up events: how long each wheel takes to move after being asked to
     from rest, and by how much it overshoots.
2. Body dynamics (body velocity command -> body velocity from the wheels).
3. Odometry vs localisation: map->base_link against odom->base_link, per body
   axis. NOT a calibration: AMCL moves its particles with this same odometry,
   so agreement only means localisation followed it (on a stand it agrees
   almost perfectly while the robot never moves).
"""

import numpy as np

from .runlog import WHEELS, col, dilate, runs_of, uniform, wrap

MCU_LIMIT = 81.0 * 2.0 * np.pi / 60.0   # firmware clamps setpoints to +-81 RPM [rad/s]
HEALTHY_CORR = 0.8   # a wheel below either of these is left out of the pooled model
HEALTHY_FIT = 50.0   # [%]


# ---------------------------------------------------------------- fit helpers

def fit_pct(y, y_hat):
    """Normalised fit, 100 = perfect, 0 = no better than the mean (MATLAB's 'fit')."""
    ok = np.isfinite(y) & np.isfinite(y_hat)
    if ok.sum() < 5:
        return np.nan
    den = np.linalg.norm(y[ok] - y[ok].mean())
    return float(100.0 * (1.0 - np.linalg.norm(y[ok] - y_hat[ok]) / den)) if den > 0 else np.nan


def active_segments(u, y, dt, tol, pad_s=2.0, min_s=2.0):
    """Stretches where the input is active, padded with rest on both sides.

    Idle time would inflate every fit, so only these are used. Each segment is
    simulated from rest, which the padding makes true.
    """
    valid = np.isfinite(u) & np.isfinite(y)
    active = dilate(np.abs(np.nan_to_num(u)) > tol, int(round(pad_s / dt))) & valid
    return runs_of(active, int(round(min_s / dt)))


def _delayed(u, theta, dt):
    """u shifted right by theta seconds (fractional delays interpolated)."""
    n = u.size
    idx = np.arange(n) - theta / dt
    return np.interp(idx, np.arange(n), u, left=u[0])


def fit_fopdt(pairs, dt, taus=None, thetas=None):
    """K e^{-theta s}/(tau s + 1) fitted by output simulation over all segments.

    pairs: list of (u, y) arrays, one per segment, each starting at rest.
    tau and theta come from a grid; K is the least squares gain for each.
    """
    taus = np.geomspace(0.03, 3.0, 40) if taus is None else np.asarray(taus)
    thetas = np.arange(0.0, 1.21, dt / 2) if thetas is None else np.asarray(thetas)
    pairs = [(u, y) for u, y in pairs if u.size > 3]
    if not pairs:
        return None
    a = np.exp(-dt / taus)[:, None]
    y_all = np.concatenate([y for _, y in pairs])

    best = None
    for theta in thetas:
        s_all = []
        for u, _ in pairs:
            ud = _delayed(u, theta, dt)
            s = np.zeros((taus.size, ud.size))
            state = np.zeros((taus.size, 1))
            for k in range(ud.size):
                state = a * state + (1.0 - a) * ud[k]
                s[:, k] = state[:, 0]
            s_all.append(s)
        s_all = np.concatenate(s_all, axis=1)
        gain = (s_all @ y_all) / np.maximum((s_all * s_all).sum(axis=1), 1e-12)
        sse = ((gain[:, None] * s_all - y_all) ** 2).sum(axis=1)
        i = int(np.argmin(sse))
        if best is None or sse[i] < best[0]:
            best = (sse[i], float(gain[i]), float(taus[i]), float(theta), gain[i] * s_all[i])
    _, gain, tau, theta, y_hat = best
    return {'gain': gain, 'tau': tau, 'dead_time': theta,
            'fit_pct': fit_pct(y_all, y_hat), 'n': int(y_all.size),
            'tau_at_grid_edge': bool(tau in (taus[0], taus[-1]))}


def simulate_motor_model(u, dt, tau_accel, tau_decel, dead_time, rest_tol):
    """agv_forward_controller's filter_wheel_velocities(), for many parameter sets at once.

    Parameters are arrays of equal length (one entry per candidate); returns
    (n_candidates, len(u)). Same logic as the C++: a breakaway dead band from
    rest, then a backward Euler first order lag whose tau depends on whether
    |w| rises or falls.
    """
    tau_accel, tau_decel, dead_time = (np.atleast_1d(np.asarray(v, float))
                                       for v in (tau_accel, tau_decel, dead_time))
    wf = np.zeros(tau_accel.size)
    elapsed = np.zeros(tau_accel.size)
    out = np.empty((tau_accel.size, u.size))
    for k, w in enumerate(u):
        if abs(w) <= rest_tol:
            elapsed[:] = 0.0
            hold = np.zeros(wf.size, bool)
        else:
            hold = (np.abs(wf) <= rest_tol) & (elapsed < dead_time)
            elapsed = np.where(hold, elapsed + dt, dead_time)
        tau = np.where(abs(w) >= np.abs(wf), tau_accel, tau_decel)
        alpha = dt / (tau + dt)
        wf = np.where(hold, wf, wf + alpha * (w - wf))
        out[:, k] = wf
    return out


def fit_motor_model(pairs, dt, rest_tol):
    """Grid fit of (motor_tau_accel, motor_tau_decel, motor_dead_time) by simulation."""
    pairs = [(u, y) for u, y in pairs if u.size > 3]
    if not pairs:
        return None
    grid_tau = np.round(np.arange(0.05, 1.501, 0.05), 3)
    grid_dead = np.round(np.arange(0.0, 1.21, dt), 3)
    ta, td, dd = (g.ravel() for g in np.meshgrid(grid_tau, grid_tau, grid_dead, indexing='ij'))
    sse = np.zeros(ta.size)
    for u, y in pairs:
        sse += ((simulate_motor_model(u, dt, ta, td, dd, rest_tol) - y) ** 2).sum(axis=1)
    i = int(np.argmin(sse))
    y_all = np.concatenate([y for _, y in pairs])
    y_hat = np.concatenate([simulate_motor_model(u, dt, ta[i], td[i], dd[i], rest_tol)[0]
                            for u, _ in pairs])
    edge = [name for name, v, g in (('motor_tau_accel', ta[i], grid_tau), ('motor_tau_decel', td[i], grid_tau),
                                     ('motor_dead_time', dd[i], grid_dead))
            if v in (g[0], g[-1]) and not (name == 'motor_dead_time' and v == 0.0)]
    return {'motor_tau_accel': float(ta[i]), 'motor_tau_decel': float(td[i]),
            'motor_dead_time': float(dd[i]), 'fit_pct': fit_pct(y_all, y_hat),
            'n': int(y_all.size), 'at_grid_edge': edge}


def motor_model_fit_pct(pairs, dt, params, rest_tol):
    """How well a given motor_* parameter set explains the data."""
    pairs = [(u, y) for u, y in pairs if u.size > 3]
    if not pairs or any(params.get(k) is None for k in
                        ('motor_tau_accel', 'motor_tau_decel', 'motor_dead_time')):
        return np.nan
    y_all = np.concatenate([y for _, y in pairs])
    y_hat = np.concatenate([
        simulate_motor_model(u, dt, params['motor_tau_accel'], params['motor_tau_decel'],
                             params['motor_dead_time'], rest_tol)[0] for u, _ in pairs])
    return fit_pct(y_all, y_hat)


def startup_events(t, u, y, dt, tol=0.3, window_s=3.0, min_level=1.0):
    """Every start from rest: delay until the wheel moves, and overshoot.

    A start is |u| crossing tol after at least 0.5 s below it, towards a
    level of at least min_level (smaller commands make the ratios
    meaningless: noise of 0.3 rad/s on 0.5 reads as 60 %). The delay is
    the time until |y| reaches half of |u| with the right sign; overshoot is
    the peak of y over the window divided by the commanded level.
    """
    events = []
    rest = int(round(0.5 / dt))
    win = int(round(window_s / dt))
    on = np.abs(np.nan_to_num(u)) > tol
    for k in range(rest, u.size - 2):
        if not on[k] or on[k - rest:k].any():
            continue
        level = np.nanmedian(u[k:k + int(round(1.0 / dt))])
        if not np.isfinite(level) or abs(level) < min_level:
            continue
        seg = y[k:k + win] * np.sign(level)
        moved = np.flatnonzero(seg >= 0.5 * abs(level))
        reverse = np.nanmin(seg) < -0.5 * abs(level) if np.isfinite(seg).any() else False
        events.append({
            't': float(t[k]),
            'level': float(level),
            'delay': float(moved[0] * dt) if moved.size else np.nan,
            'overshoot': float(np.nanmax(seg) / abs(level)) if np.isfinite(seg).any() else np.nan,
            'reversed': bool(reverse),
        })
    return events


# ------------------------------------------------------------------- layers

def identify_wheels(run, current):
    """Per wheel and pooled actuator models, start-up statistics and health."""
    w = run.wheels
    dt = run.dt
    rest_tol = float(current.get('wheel_at_rest_tolerance', 0.05))
    cols = []
    for k in WHEELS:
        sent = col(w, f'{k}_sent')
        if not np.isfinite(sent).any():          # logs from before velocity_cmd_sent existed
            sent = col(w, f'{k}_ref')
        cols += [np.clip(sent, -MCU_LIMIT, MCU_LIMIT), col(w, f'{k}_meas')]
    grid, res = uniform(col(w, 't'), cols, dt)
    t = grid - grid[0]

    per_wheel, wheel_pairs, series = {}, {}, {}
    for i, k in enumerate(WHEELS):
        u, y = res[2 * i], res[2 * i + 1]
        segs = active_segments(u, y, dt, tol=0.3)
        pairs = [(u[a:b], y[a:b]) for a, b in segs]
        wheel_pairs[k] = pairs
        ok = np.isfinite(u) & np.isfinite(y)
        moving = ok & (np.abs(u) > 0.5) & (np.abs(y) > 0.5)
        events = startup_events(t, u, y, dt)
        delays = np.array([e['delay'] for e in events], float)
        overs = np.array([e['overshoot'] for e in events], float)
        fopdt = fit_fopdt(pairs, dt)
        motor = fit_motor_model(pairs, dt, rest_tol)
        per_wheel[k] = {
            'samples_active': int(sum(b - a for a, b in segs)),
            'corr': float(np.corrcoef(u[ok], y[ok])[0, 1]) if ok.sum() > 5 else np.nan,
            'sign_agreement': float(np.mean(np.sign(u[moving]) == np.sign(y[moving])))
            if moving.any() else np.nan,
            'saturated_frac': float(np.mean(np.abs(res[2 * i][ok]) >= MCU_LIMIT - 1e-6))
            if ok.any() else np.nan,
            'fopdt': fopdt,
            'motor_model': motor,
            'current_model_fit_pct': motor_model_fit_pct(pairs, dt, current, rest_tol),
            'startups': {
                'count': len(events),
                'delay_median': float(np.nanmedian(delays)) if np.isfinite(delays).any() else np.nan,
                'delay_max': float(np.nanmax(delays)) if np.isfinite(delays).any() else np.nan,
                'never_moved': int(np.sum(~np.isfinite(delays))),
                'overshoot_median': float(np.nanmedian(overs)) if np.isfinite(overs).any() else np.nan,
                'overshoot_max': float(np.nanmax(overs)) if np.isfinite(overs).any() else np.nan,
                'reversed': int(sum(e['reversed'] for e in events)),
            },
            'events': events,
        }
        series[k] = (t, u, y)

    # The controller has one motor model for all four wheels, so it is fitted
    # on all of them together -- but only on wheels that actually follow their
    # setpoint. A faulty wheel would drag the fit towards a model of the fault.
    healthy = [k for k, w in per_wheel.items()
               if np.isfinite(w['corr']) and w['corr'] >= HEALTHY_CORR
               and (w['fopdt'] or {}).get('fit_pct', -np.inf) >= HEALTHY_FIT]
    used = healthy or list(WHEELS)
    pooled_pairs = [p for k in used for p in wheel_pairs[k]]
    pooled = {
        'wheels_used': used,
        'wheels_excluded': [k for k in WHEELS if k not in used],
        'fopdt': fit_fopdt(pooled_pairs, dt),
        'motor_model': fit_motor_model(pooled_pairs, dt, rest_tol),
        'current_model_fit_pct': motor_model_fit_pct(pooled_pairs, dt, current, rest_tol),
    }
    return {'per_wheel': per_wheel, 'pooled': pooled, 'series': series, 'dt': dt,
            'rest_tol': rest_tol}


def identify_body(run):
    """Body velocity command (after the watchdog) -> body velocity from the wheels."""
    w = run.wheels
    dt = run.dt
    out, series = {}, {}
    axes = (('vx', 0.02), ('vy', 0.02), ('wz', 0.03))
    cols = []
    for a, _ in axes:
        cols += [col(w, f'ref_{a}'), col(w, f'meas_{a}')]
    if not np.isfinite(cols[0]).any():
        return {'axes': {}, 'series': {}}
    grid, res = uniform(col(w, 't'), cols, dt)
    for i, (a, tol) in enumerate(axes):
        u, y = res[2 * i], res[2 * i + 1]
        segs = active_segments(u, y, dt, tol=tol)
        out[a] = fit_fopdt([(u[s:e], y[s:e]) for s, e in segs], dt)
        series[a] = (grid - grid[0], u, y)
    return {'axes': out, 'series': series}


def calibrate_odometry(run, window_s=2.0, step_s=0.5):
    """Localised motion (map->base_link) against wheel odometry (odom->base_link), per body axis.

    Over sliding windows, both displacements are expressed in the body frame at
    the start of the window and regressed through the origin with outliers
    (AMCL jumps) rejected. A scale well below 1 means localisation rejected
    part of the odometry; a scale near 1 does NOT prove the odometry right.
    """
    tf = run.tf
    dt = run.dt
    names = ['map_base_x', 'map_base_y', 'map_base_yaw', 'odom_base_x', 'odom_base_y', 'odom_base_yaw']
    _, (mx, my, myaw, ox, oy, oyaw) = uniform(col(tf, 't'), [col(tf, n) for n in names], dt)
    n = int(round(window_s / dt))
    step = max(1, int(round(step_s / dt)))
    rows = []
    for i in range(0, mx.size - n, step):
        j = i + n
        vals = (mx[i], my[i], myaw[i], ox[i], oy[i], oyaw[i], mx[j], my[j], myaw[j], ox[j], oy[j], oyaw[j])
        if not np.all(np.isfinite(vals)):
            continue
        dmx, dmy = mx[j] - mx[i], my[j] - my[i]
        dox, doy = ox[j] - ox[i], oy[j] - oy[i]
        cm, sm = np.cos(myaw[i]), np.sin(myaw[i])
        co, so = np.cos(oyaw[i]), np.sin(oyaw[i])
        rows.append((cm * dmx + sm * dmy, -sm * dmx + cm * dmy, wrap(myaw[j] - myaw[i]),
                     co * dox + so * doy, -so * dox + co * doy, wrap(oyaw[j] - oyaw[i])))
    if not rows:
        return None
    r = np.array(rows)
    result = {'window_s': window_s, 'windows': len(rows), 'pairs': {}}
    for name, (truth, odo, min_motion) in {
            'x': (r[:, 0], r[:, 3], 0.05), 'y': (r[:, 1], r[:, 4], 0.05),
            'yaw': (r[:, 2], r[:, 5], 0.05)}.items():
        m = np.abs(odo) > min_motion
        result['pairs'][name] = (odo[m], truth[m])
        result[name] = _robust_scale(odo[m], truth[m])
    return result


def _robust_scale(x, y, iters=5):
    """y = k x through the origin, refitted without residuals beyond 3 MAD."""
    if x.size < 5:
        return {'scale': np.nan, 'n': int(x.size), 'r2': np.nan}
    keep = np.ones(x.size, bool)
    for _ in range(iters):
        k = float(x[keep] @ y[keep] / (x[keep] @ x[keep]))
        res = y - k * x
        mad = np.median(np.abs(res[keep] - np.median(res[keep]))) * 1.4826 + 1e-9
        new = np.abs(res) <= 3.0 * mad
        if new.sum() < 5 or np.array_equal(new, keep):
            break
        keep = new
    resid = y[keep] - k * x[keep]
    tot = ((y[keep] - y[keep].mean()) ** 2).sum()
    return {'scale': k, 'n': int(keep.sum()), 'outliers': int((~keep).sum()),
            'r2': float(1.0 - (resid ** 2).sum() / tot) if tot > 0 else np.nan}


def suggestions(current, wheels, odo=None, strafe_gain=None):
    """Parameter values implied by the wheel fits. Starting points for tuning, not verdicts.

    Nothing is derived from the odometry comparison: AMCL propagates its
    particles with the same wheel odometry, so it is not an independent
    reference (on a stand it follows the odometry almost exactly). Geometry
    and strafe gain need a ground truth, e.g. a measured straight run.
    """
    s = {}
    motor = (wheels or {}).get('pooled', {}).get('motor_model')
    if motor:
        s['custom_controller'] = {k: motor[k] for k in
                                  ('motor_tau_accel', 'motor_tau_decel', 'motor_dead_time')}
    return s
