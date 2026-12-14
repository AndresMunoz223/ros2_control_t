"""Navigation diagnosis: localisation health and path following, per goal."""

import numpy as np

from .runlog import col, runs_of, wrap


def _stats(a):
    a = np.asarray(a, float)
    a = a[np.isfinite(a)]
    if a.size == 0:
        return {'median': np.nan, 'p95': np.nan, 'max': np.nan}
    return {'median': float(np.median(a)), 'p95': float(np.percentile(a, 95)),
            'max': float(a.max())}


def travelled(run):
    """Distance and rotation of the wheel odometry, sample by sample."""
    x, y, yaw = (col(run.tf, f'odom_base_{a}') for a in ('x', 'y', 'yaw'))
    d = np.hypot(np.diff(x), np.diff(y))
    r = np.abs(wrap(np.diff(yaw)))
    return np.nan_to_num(d), np.nan_to_num(r)


def localization(run, jump_m=0.02, jump_rad=np.radians(1.0)):
    """Particle spread, AMCL/slam corrections against distance travelled, lidar health."""
    loc, tf = run.loc, run.tf
    t = col(loc, 't_rel')
    out = {}

    # --- particle cloud / pose covariance
    spread = col(loc, 'pf_spread')
    n = col(loc, 'pf_n')
    out['has_particles'] = bool(np.isfinite(spread).any())
    out['pf_spread'] = _stats(spread)
    out['pf_std_yaw'] = _stats(col(loc, 'pf_std_yaw'))
    out['pf_neff_ratio'] = _stats(col(loc, 'pf_neff') / n)
    out['pose_std_xy'] = _stats(np.hypot(col(loc, 'pose_std_x'), col(loc, 'pose_std_y')))
    out['pose_std_yaw'] = _stats(col(loc, 'pose_std_yaw'))
    out['spread_over_0p3_s'] = float(np.sum(spread > 0.3) * run.dt)
    upd_t = t[col(loc, 'pf_updates') > 0] if out['has_particles'] else t[col(loc, 'pose_updates') > 0]
    out['filter_updates'] = int(upd_t.size)
    out['filter_update_gap'] = _stats(np.diff(upd_t)) if upd_t.size > 1 else _stats([])

    # --- corrections: every change of map->odom is the localisation moving the robot
    mx, my, myaw = (col(tf, f'map_odom_{a}') for a in ('x', 'y', 'yaw'))
    dtr = np.hypot(np.diff(mx), np.diff(my))
    drot = np.abs(wrap(np.diff(myaw)))
    ok = np.isfinite(dtr) & np.isfinite(drot)
    jumps = ok & ((dtr > jump_m) | (drot > jump_rad))
    dist, rot = travelled(run)
    total_d, total_r = float(dist.sum()), float(rot.sum())
    out['distance_m'] = total_d
    out['rotation_rad'] = total_r
    out['corrections'] = {
        'count': int(jumps.sum()),
        'translation': _stats(dtr[jumps]),
        'rotation': _stats(drot[jumps]),
        'sum_translation_m': float(np.nansum(dtr[ok])),
        'sum_rotation_rad': float(np.nansum(drot[ok])),
    }
    # how wrong the odometry is, as seen by the localisation
    out['odom_drift_pct'] = (100.0 * out['corrections']['sum_translation_m'] / total_d
                             if total_d > 0.5 else np.nan)
    out['odom_yaw_drift_deg_per_m'] = (np.degrees(out['corrections']['sum_rotation_rad']) / total_d
                                       if total_d > 0.5 else np.nan)
    out['jump_times'] = col(tf, 't_rel')[1:][jumps]
    out['jump_sizes'] = dtr[jumps]

    # --- lidar and TF
    valid = col(loc, 'scan_valid') / col(loc, 'scan_n')
    scan_age = col(loc, 'scan_age')
    out['scan_valid_frac'] = _stats(valid)
    out['scan_min_range'] = _stats(col(loc, 'scan_min'))
    out['scan_gaps'] = len(runs_of(scan_age > 0.3))
    out['tf_gaps'] = len(runs_of(col(tf, 'map_base_age') > 0.3))
    out['relocalisations'] = int(np.nanmax(col(loc, 'initialpose_n'))) \
        if np.isfinite(col(loc, 'initialpose_n')).any() else 0
    return out


def goals(run, max_lin_speed=0.2, max_yaw_rate=0.3, pos_tol=0.08, yaw_tol=0.05):
    """Split the run at every new /goal_pose and score each attempt."""
    c, tf = run.ctl, run.tf
    t = col(c, 't_rel')
    goal_n = np.nan_to_num(col(c, 'goal_n'))
    starts = list(np.flatnonzero(np.diff(goal_n) > 0) + 1)
    if not starts:
        return []
    ends = starts[1:] + [len(c)]
    bx, by, byaw = (col(tf, f'map_base_{a}') for a in ('x', 'y', 'yaw'))
    ctl_age = col(c, 'ctl_age')
    aligning = col(c, 'ctl_aligning')
    xte = col(c, 'xte')
    out_x, out_y, out_yaw = (col(c, f'ctl_out_{a}') for a in ('x', 'y', 'yaw'))
    controlling = np.isfinite(out_x)

    results = []
    for k, (a, b) in enumerate(zip(starts, ends)):
        sl = slice(a, b)
        ctl_rows = np.flatnonzero(controlling[sl]) + a
        al_rows = np.flatnonzero(aligning[sl] == 1) + a
        done = None
        if al_rows.size:
            after = np.flatnonzero((ctl_age[al_rows[-1]:b] > 0.3)) + al_rows[-1]
            done = int(after[0]) if after.size else None
        end = done if done is not None else b - 1
        travel_end = al_rows[0] if al_rows.size else end
        travel = np.zeros(len(c), bool)
        if ctl_rows.size:
            travel[ctl_rows[0]:travel_end] = True
        pex, pey = col(c, 'path_end_x')[end], col(c, 'path_end_y')[end]
        gyaw = col(c, 'goal_yaw')[end]
        out_xy = np.hypot(out_x, out_y)
        r = {
            'goal': k + 1,
            't_start': float(t[a]),
            'goal_xy': (float(col(c, 'goal_x')[a]), float(col(c, 'goal_y')[a])),
            'goal_yaw': float(gyaw),
            'path_len': float(col(c, 'path_len')[min(a + 5, b - 1)]),
            'reached': done is not None,
            'aborted': done is None and b < len(c),
            'travel_s': float(t[travel_end] - t[ctl_rows[0]]) if ctl_rows.size else np.nan,
            'align_s': float(t[end] - t[al_rows[0]]) if al_rows.size else np.nan,
            'final_pos_err': float(np.hypot(bx[end] - pex, by[end] - pey)),
            'final_yaw_err': float(wrap(gyaw - byaw[end])) if np.isfinite(gyaw) else np.nan,
            'xte_rms': float(np.sqrt(np.nanmean(xte[travel] ** 2))) if travel.any() else np.nan,
            'xte_max': float(np.nanmax(np.abs(xte[travel]))) if travel.any() else np.nan,
            'speed_limited_frac': float(np.mean(out_xy[travel] > max_lin_speed)) if travel.any() else np.nan,
            'yaw_limited_frac': float(np.mean(np.abs(out_yaw[sl][controlling[sl]]) >= max_yaw_rate - 1e-6))
            if controlling[sl].any() else np.nan,
        }
        r['mean_speed'] = r['path_len'] / r['travel_s'] if r['travel_s'] and r['travel_s'] > 0 else np.nan
        r['pos_ok'] = r['final_pos_err'] <= np.hypot(pos_tol, pos_tol) + 0.02
        r['yaw_ok'] = abs(r['final_yaw_err']) <= yaw_tol + 0.02 if np.isfinite(r['final_yaw_err']) else None
        results.append(r)
    return results


def velocity_tracking(run):
    """Commanded body velocity against what the wheels did, plus watchdog stops."""
    w = run.wheels
    out = {}
    for a in ('vx', 'vy', 'wz'):
        ref, meas = col(w, f'ref_{a}'), col(w, f'meas_{a}')
        ok = np.isfinite(ref) & np.isfinite(meas) & (np.abs(ref) > 1e-3)
        out[a] = {'rmse': float(np.sqrt(np.mean((ref[ok] - meas[ok]) ** 2))) if ok.any() else np.nan,
                  'ratio': float(np.median(meas[ok] / ref[ok])) if ok.sum() > 10 else np.nan}
    # The controller zeroes its command once the last /agv/cmd_vel is older than
    # cmd_timeout_ms (700 ms). A zero reference right after a new command is
    # just the logger seeing it before the controller's next cycle, so only
    # zeros with a stale command count.
    cmd = np.hypot(col(w, 'cmd_vx'), col(w, 'cmd_vy'))
    ref = np.hypot(col(w, 'ref_vx'), col(w, 'ref_vy'))
    stale = col(w, 'cmd_age') > 0.7
    out['watchdog_stops'] = len(runs_of((cmd > 1e-3) & (ref < 1e-6) & stale))
    return out
