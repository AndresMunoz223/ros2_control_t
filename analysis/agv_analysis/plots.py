"""Figures for the report. Every function writes one PNG and returns its file name."""

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from .runlog import WHEELS, col  # noqa: E402
from .vehicle_model import simulate_motor_model  # noqa: E402

C = {'cmd': '#1f77b4', 'meas': '#d62728', 'model': '#2ca02c', 'cur': '#7f7f7f',
     'truth': '#9467bd', 'odom': '#ff7f0e'}


def _save(fig, out, name):
    fig.tight_layout()
    fig.savefig(out / name, dpi=110)
    plt.close(fig)
    return name


def simulate_fopdt(u, dt, gain, tau, theta):
    """Same recursion as vehicle_model.fit_fopdt, from rest."""
    u = np.nan_to_num(u)
    idx = np.arange(u.size) - theta / dt
    ud = np.interp(idx, np.arange(u.size), u, left=0.0)
    a = np.exp(-dt / tau)
    y = np.zeros(u.size)
    state = 0.0
    for k in range(u.size):
        state = a * state + (1 - a) * ud[k]
        y[k] = gain * state
    return y


def wheel_tracking(out, ident, current):
    pooled = ident['pooled']['motor_model']
    fig, axes = plt.subplots(4, 1, figsize=(13, 10), sharex=True)
    for ax, k in zip(axes, WHEELS):
        t, u, y = ident['series'][k]
        ax.plot(t, u, color=C['cmd'], lw=1, label='sent to MCU')
        ax.plot(t, y, color=C['meas'], lw=1, label='measured')
        u0 = np.nan_to_num(u)
        if pooled:
            ax.plot(t, simulate_motor_model(u0, ident['dt'], pooled['motor_tau_accel'],
                                            pooled['motor_tau_decel'], pooled['motor_dead_time'],
                                            ident['rest_tol'])[0],
                    color=C['model'], lw=1, ls='--', label='fitted controller model')
        if all(current.get(p) is not None for p in ('motor_tau_accel', 'motor_tau_decel', 'motor_dead_time')):
            ax.plot(t, simulate_motor_model(u0, ident['dt'], current['motor_tau_accel'],
                                            current['motor_tau_decel'], current['motor_dead_time'],
                                            ident['rest_tol'])[0],
                    color=C['cur'], lw=0.8, ls=':', label='current controller model')
        w = ident['per_wheel'][k]
        f = w['fopdt'] or {}
        ax.set_ylabel(f'{k} [rad/s]')
        ax.set_title(f"{k}: corr {w['corr']:.2f}, FOPDT fit {f.get('fit_pct', np.nan):.0f} %, "
                     f"start delay median {w['startups']['delay_median']:.2f} s, "
                     f"overshoot max {w['startups']['overshoot_max']:.2f}x", fontsize=9, loc='left')
        ax.grid(alpha=0.3)
    axes[0].legend(loc='upper right', fontsize=8, ncol=4)
    axes[-1].set_xlabel('time [s]')
    return _save(fig, out, 'wheels_tracking.png')


def wheel_startups(out, ident):
    dt = ident['dt']
    pooled = ident['pooled']['fopdt']
    fig, axes = plt.subplots(1, 4, figsize=(15, 3.8), sharey=True)
    for ax, k in zip(axes, WHEELS):
        t, u, y = ident['series'][k]
        for e in ident['per_wheel'][k]['events']:
            i = int(np.searchsorted(t, e['t']))
            seg = slice(max(0, i - 5), min(t.size, i + int(3.0 / dt)))
            ax.plot(t[seg] - t[i], y[seg] / e['level'], color=C['meas'], alpha=0.5, lw=1)
        if pooled:
            tt = np.arange(-5, int(3.0 / dt)) * dt
            step = (tt >= 0).astype(float)
            ax.plot(tt, simulate_fopdt(step, dt, pooled['gain'], pooled['tau'], pooled['dead_time']),
                    color=C['model'], lw=2, label='FOPDT, healthy wheels')
        ax.axhline(1.0, color='k', lw=0.8, ls=':')
        excluded = ' (excluded from model)' if k in ident['pooled'].get('wheels_excluded', []) else ''
        ax.set_title(f"{k}: {ident['per_wheel'][k]['startups']['count']} starts from rest{excluded}", fontsize=9)
        ax.set_xlabel('time since command [s]')
        ax.grid(alpha=0.3)
    axes[0].set_ylabel('measured / commanded')
    axes[0].legend(fontsize=8)
    return _save(fig, out, 'wheel_startups.png')


def body_velocity(out, body):
    if not body['series']:
        return None
    fig, axes = plt.subplots(3, 1, figsize=(13, 7), sharex=True)
    units = {'vx': 'm/s', 'vy': 'm/s', 'wz': 'rad/s'}
    for ax, a in zip(axes, ('vx', 'vy', 'wz')):
        t, u, y = body['series'][a]
        ax.plot(t, u, color=C['cmd'], lw=1, label='commanded (after watchdog)')
        ax.plot(t, y, color=C['meas'], lw=1, label='from wheel encoders')
        f = body['axes'].get(a) or {}
        if f:
            ax.plot(t, simulate_fopdt(u, t[1] - t[0], f['gain'], f['tau'], f['dead_time']),
                    color=C['model'], lw=1, ls='--', label='FOPDT')
        ax.set_ylabel(f'{a} [{units[a]}]')
        ax.set_title(f"{a}: K={f.get('gain', np.nan):.2f}, tau={f.get('tau', np.nan):.2f} s, "
                     f"dead time={f.get('dead_time', np.nan):.2f} s, fit {f.get('fit_pct', np.nan):.0f} %",
                     fontsize=9, loc='left')
        ax.grid(alpha=0.3)
    axes[0].legend(fontsize=8, ncol=3)
    axes[-1].set_xlabel('time [s]')
    return _save(fig, out, 'body_velocity.png')


def odometry_vs_localisation(out, odo):
    if not odo:
        return None
    fig, axes = plt.subplots(1, 3, figsize=(14, 4.2))
    for ax, a, unit in zip(axes, ('x', 'y', 'yaw'), ('m', 'm', 'rad')):
        x, y = odo['pairs'][a]
        ax.scatter(x, y, s=8, alpha=0.5, color=C['truth'])
        k = odo[a]['scale']
        if x.size:
            lim = np.nanmax(np.abs(np.concatenate([x, y]))) * 1.1
            ax.plot([-lim, lim], [-lim, lim], color='k', lw=0.8, ls=':', label='ideal (1.0)')
            if np.isfinite(k):
                ax.plot([-lim, lim], [-k * lim, k * lim], color=C['model'], lw=1.5, label=f'fit {k:.3f}')
        ax.set_xlabel(f'wheel odometry, {odo["window_s"]:.0f} s window [{unit}]')
        ax.set_ylabel(f'localisation [{unit}]')
        ax.set_title(f'body {a}: scale {k:.3f} (n={odo[a]["n"]}), not ground truth', fontsize=9)
        ax.legend(fontsize=8)
        ax.grid(alpha=0.3)
    return _save(fig, out, 'odometry_vs_localisation.png')


def trajectory(out, run, goals):
    tf, c, loc = run.tf, run.ctl, run.loc
    fig, ax = plt.subplots(figsize=(8, 8))
    bx, by = col(tf, 'map_base_x'), col(tf, 'map_base_y')
    ax.plot(bx, by, color=C['meas'], lw=1.5, label='robot (map->base_link)')
    # odometry drawn in the map frame through the first valid map->odom
    i0 = np.flatnonzero(np.isfinite(col(tf, 'map_odom_x')) & np.isfinite(col(tf, 'odom_base_x')))
    if i0.size:
        i0 = i0[0]
        mx, my, myaw = (col(tf, f'map_odom_{a}')[i0] for a in ('x', 'y', 'yaw'))
        ox, oy = col(tf, 'odom_base_x'), col(tf, 'odom_base_y')
        ax.plot(mx + np.cos(myaw) * ox - np.sin(myaw) * oy, my + np.sin(myaw) * ox + np.cos(myaw) * oy,
                color=C['odom'], lw=1, ls='--', label='wheel odometry (no corrections)')
    sp = col(loc, 'pf_spread')
    px, py = col(loc, 'pf_x'), col(loc, 'pf_y')
    for i in range(0, len(sp), max(1, int(5.0 / run.dt))):
        if np.isfinite(sp[i]) and np.isfinite(px[i]):
            ax.add_patch(plt.Circle((px[i], py[i]), sp[i], fill=False, color=C['truth'], alpha=0.4))
    ex, ey = col(c, 'path_end_x'), col(c, 'path_end_y')
    for g in goals:
        gx, gy = g['goal_xy']
        ax.plot(gx, gy, marker='*', ms=14, color='k' if g['reached'] else 'r')
        if np.isfinite(g['goal_yaw']):
            ax.arrow(gx, gy, 0.25 * np.cos(g['goal_yaw']), 0.25 * np.sin(g['goal_yaw']),
                     head_width=0.06, color='k', lw=1)
        ax.annotate(str(g['goal']), (gx, gy), xytext=(6, 6), textcoords='offset points')
    ax.plot([], [], marker='*', ls='', color='k', label='goal (red: not reached)')
    ax.plot([], [], marker='o', ls='', mfc='none', color=C['truth'], label='particle spread (every 5 s)')
    ax.plot(ex, ey, '.', ms=2, color='k', alpha=0.2)
    ax.set_aspect('equal')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.legend(fontsize=8, loc='best')
    ax.grid(alpha=0.3)
    return _save(fig, out, 'trajectory.png')


def localization(out, run, loc_diag):
    loc = run.loc
    t = col(loc, 't_rel')
    fig, axes = plt.subplots(4, 1, figsize=(13, 9), sharex=True)
    axes[0].plot(t, col(loc, 'pf_spread'), label='particle spread (rms) [m]')
    axes[0].plot(t, np.hypot(col(loc, 'pose_std_x'), col(loc, 'pose_std_y')), label='pose std xy [m]')
    axes[1].plot(t, np.degrees(col(loc, 'pf_std_yaw')), label='particle std yaw [deg]')
    axes[1].plot(t, np.degrees(col(loc, 'pose_std_yaw')), label='pose std yaw [deg]')
    axes[2].stem(loc_diag['jump_times'], loc_diag['jump_sizes'], basefmt=' ')
    axes[2].set_ylabel('correction [m]')
    axes[2].set_title('localisation corrections (map->odom steps)', fontsize=9, loc='left')
    axes[3].plot(t, col(loc, 'scan_valid') / col(loc, 'scan_n'), label='valid beam fraction')
    axes[3].plot(t, col(loc, 'pf_neff') / col(loc, 'pf_n'), label='particle N_eff / N')
    for ax in axes:
        ax.grid(alpha=0.3)
        if ax.get_legend_handles_labels()[0]:
            ax.legend(fontsize=8, loc='upper right')
    axes[-1].set_xlabel('time [s]')
    return _save(fig, out, 'localization.png')


def control(out, run, goals):
    c = run.ctl
    t = col(c, 't_rel')
    fig, axes = plt.subplots(4, 1, figsize=(13, 10), sharex=True)
    axes[0].plot(t, col(c, 'xte'), label='cross-track error [m]')
    axes[0].plot(t, col(c, 'dist_to_end'), label='distance to path end [m]', alpha=0.6)
    axes[1].plot(t, col(c, 'ctl_err_x'), label='err x [m]')
    axes[1].plot(t, col(c, 'ctl_err_y'), label='err y [m]')
    axes[1].plot(t, np.hypot(col(c, 'ctl_out_x'), col(c, 'ctl_out_y')), label='|PID out xy| [m/s]', color='k', lw=0.8)
    axes[1].axhline(0.2, color='k', ls=':', lw=0.8)
    axes[2].plot(t, np.degrees(col(c, 'ctl_err_yaw')), label='yaw error [deg]')
    axes[2].plot(t, np.degrees(col(c, 'ctl_ref_yaw')), label='yaw ref [deg]', alpha=0.6)
    axes[2].plot(t, np.degrees(col(c, 'ctl_fb_yaw')), label='yaw [deg]', alpha=0.6)
    axes[3].plot(t, col(c, 'cmd_vx'), label='cmd vx [m/s]')
    axes[3].plot(t, col(c, 'cmd_vy'), label='cmd vy [m/s]')
    axes[3].plot(t, col(c, 'cmd_wz'), label='cmd wz [rad/s]')
    al = col(c, 'ctl_aligning') == 1
    for ax in axes:
        for g in goals:
            ax.axvline(g['t_start'], color='k', lw=0.6, alpha=0.5)
        ax.fill_between(t, 0, 1, where=al, transform=ax.get_xaxis_transform(), color='y', alpha=0.15)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc='upper right', ncol=3)
    axes[0].set_title('vertical lines: new goal; yellow: aligning to the goal heading', fontsize=9, loc='left')
    axes[-1].set_xlabel('time [s]')
    return _save(fig, out, 'control.png')
