#!/usr/bin/env python3
"""Analyse ros2_logs sessions: vehicle model identification and navigation diagnosis.

    python3 analysis/analyze_run.py                       # ros2_logs/latest
    python3 analysis/analyze_run.py 2026-12-09_15-02-49_navigation
    python3 analysis/analyze_run.py --all                 # every session
    python3 analysis/analyze_run.py path/to/session --no-plots

Writes <session>/analysis/: report.md (start here), model.yaml (identified
parameters and suggested values) and the figures. Runs on the host or in the
container: needs numpy, pandas, matplotlib and PyYAML only.
"""

import argparse
import datetime
import math
import os
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))

from agv_analysis import navigation, plots, vehicle_model  # noqa: E402
from agv_analysis.runlog import WHEELS, load_run, resolve_sessions  # noqa: E402

# Position controller constants (hard-coded in position_controler_node_path.py)
POS_CTRL = {'max_lin_speed': 0.2, 'max_yaw_rate': 0.3, 'pos_tolerance': 0.08,
            'yaw_tolerance': 0.05, 'strafe_gain': 1.8}


# ------------------------------------------------------------------ helpers

def f(v, fmt='.2f', unit=''):
    """Format a number for the report; '–' for missing."""
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return '–'
    if isinstance(v, bool):
        return 'yes' if v else 'no'
    return f'{v:{fmt}}{unit}'


def plain(o):
    """numpy -> plain Python for YAML, dropping series."""
    if isinstance(o, dict):
        return {k: plain(v) for k, v in o.items() if k not in ('series', 'events', 'pairs')}
    if isinstance(o, (list, tuple)):
        return [plain(v) for v in o]
    if isinstance(o, (np.floating, float)):
        return None if not math.isfinite(o) else round(float(o), 5)
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, np.bool_):
        return bool(o)
    if isinstance(o, np.ndarray):
        return None
    return o


def table(headers, rows):
    out = ['| ' + ' | '.join(headers) + ' |', '|' + '---|' * len(headers)]
    out += ['| ' + ' | '.join(str(c) for c in r) + ' |' for r in rows]
    return '\n'.join(out)


# ------------------------------------------------------------------ checks

def wheel_flags(wheels):
    flags = []
    for k, w in wheels['per_wheel'].items():
        fit = (w['fopdt'] or {}).get('fit_pct', np.nan)
        st = w['startups']
        if np.isfinite(w['corr']) and (w['corr'] < 0.8 or fit < 60):
            flags.append(f'**{k}** tracks its setpoint poorly (corr {w["corr"]:.2f}, FOPDT fit {fit:.0f} %): '
                         'check the motor, encoder and MCU speed loop of this wheel.')
        if np.isfinite(w['sign_agreement']) and w['sign_agreement'] < 0.9:
            flags.append(f'**{k}** turns the wrong way {100 * (1 - w["sign_agreement"]):.0f} % of the time '
                         'while both command and measurement are clearly non-zero.')
        if st['reversed']:
            flags.append(f'**{k}** moved backwards on {st["reversed"]} of {st["count"]} starts.')
        if np.isfinite(st['delay_median']) and st['delay_median'] > 0.6:
            flags.append(f'**{k}** takes {st["delay_median"]:.2f} s (median, max {st["delay_max"]:.2f} s) '
                         'to start moving from rest: stiction or a slow MCU loop.')
        if st['never_moved']:
            flags.append(f'**{k}** did not reach half the commanded speed within 3 s on '
                         f'{st["never_moved"]} of {st["count"]} starts.')
        if np.isfinite(st['overshoot_max']) and st['overshoot_max'] > 1.5:
            flags.append(f'**{k}** overshoots up to {st["overshoot_max"]:.1f}x the command after starting '
                         '(median {:.1f}x): typical of an integrator winding up while the wheel is stuck.'
                         .format(st['overshoot_median']))
        if np.isfinite(w['saturated_frac']) and w['saturated_frac'] > 0.02:
            flags.append(f'**{k}** setpoint at the ±81 RPM firmware limit {100 * w["saturated_frac"]:.0f} % of the time.')
    return flags


def odometry_flags(odo):
    """Large disagreement means localisation is correcting the odometry a lot.

    Close agreement is not reported: AMCL moves with the odometry, so it can
    agree with odometry that is wrong (it did, on the stand).
    """
    flags = []
    if not odo:
        return flags
    for a, label in (('x', 'forward'), ('y', 'strafe'), ('yaw', 'rotation')):
        k = odo[a]['scale']
        if np.isfinite(k) and abs(k - 1.0) > 0.25 and odo[a]['n'] >= 10:
            flags.append(f'Localisation and wheel odometry disagree on {label} motion '
                         f'(scale {k:.2f}, {odo[a]["n"]} windows).')
    return flags


def localization_flags(loc):
    flags = []
    if loc['has_particles'] and loc['pf_spread']['p95'] > 0.5:
        flags.append(f'Particle spread reaches {loc["pf_spread"]["p95"]:.2f} m (p95): the filter is unsure '
                     'for long stretches.')
    if loc['corrections']['translation']['max'] > 0.2:
        flags.append(f'Localisation corrected the pose by up to {loc["corrections"]["translation"]["max"]:.2f} m '
                     'in one step: the controller sees these as jumps of the robot.')
    if np.isfinite(loc['odom_drift_pct']) and loc['odom_drift_pct'] > 10:
        flags.append(f'Corrections add up to {loc["odom_drift_pct"]:.0f} % of the distance travelled: '
                     'the wheel odometry drifts a lot.')
    if loc['has_particles'] and loc['pf_neff_ratio']['median'] < 0.3:
        flags.append('Effective particle count is below 30 % of the cloud most of the time: particle depletion.')
    if loc['scan_gaps']:
        flags.append(f'The lidar went quiet for more than 0.3 s {loc["scan_gaps"]} times.')
    if loc['tf_gaps']:
        flags.append(f'map->base_link was stale for more than 0.3 s {loc["tf_gaps"]} times.')
    if loc['relocalisations']:
        flags.append(f'The pose was reset from rviz {loc["relocalisations"]} times.')
    return flags


def control_flags(goals, track):
    flags = []
    for g in goals:
        if g['aborted']:
            flags.append(f'Goal {g["goal"]} was replaced by the next one before it was reached.')
        elif not g['reached']:
            flags.append(f'Goal {g["goal"]} was not reached by the end of the run.')
        elif not g['pos_ok']:
            flags.append(f'Goal {g["goal"]} finished {g["final_pos_err"]:.2f} m from the path end.')
        if g['reached'] and g['yaw_ok'] is False:
            flags.append(f'Goal {g["goal"]} finished {math.degrees(g["final_yaw_err"]):.1f}° off the goal heading.')
        if np.isfinite(g['align_s']) and g['align_s'] > 8:
            flags.append(f'Goal {g["goal"]} spent {g["align_s"]:.1f} s turning to the goal heading: '
                         'kp_yaw is low.')
        if np.isfinite(g['xte_max']) and g['xte_max'] > 0.25:
            flags.append(f'Goal {g["goal"]} strayed {g["xte_max"]:.2f} m from the path.')
    if track.get('watchdog_stops'):
        flags.append(f'The 700 ms command watchdog stopped the robot {track["watchdog_stops"]} times '
                     'while a command was still present (late commands).')
    return flags


# ------------------------------------------------------------------ report

def analyse(path, make_plots=True):
    run = load_run(path)
    out = run.path / 'analysis'
    out.mkdir(exist_ok=True)
    current = run.node_params('/custom_controller')

    wheels = vehicle_model.identify_wheels(run, current)
    body = vehicle_model.identify_body(run)
    odo = vehicle_model.calibrate_odometry(run)
    sugg = vehicle_model.suggestions(current, wheels)
    loc = navigation.localization(run)
    goals = navigation.goals(run, POS_CTRL['max_lin_speed'], POS_CTRL['max_yaw_rate'],
                             POS_CTRL['pos_tolerance'], POS_CTRL['yaw_tolerance'])
    track = navigation.velocity_tracking(run)

    figs = {}
    if make_plots:
        figs['wheels'] = plots.wheel_tracking(out, wheels, current)
        figs['startups'] = plots.wheel_startups(out, wheels)
        figs['body'] = plots.body_velocity(out, body)
        figs['odo'] = plots.odometry_vs_localisation(out, odo)
        figs['traj'] = plots.trajectory(out, run, goals)
        figs['loc'] = plots.localization(out, run, loc)
        figs['ctl'] = plots.control(out, run, goals)

    flags = {'Vehicle': wheel_flags(wheels),
             'Localisation': localization_flags(loc) + odometry_flags(odo),
             'Control': control_flags(goals, track)}

    model = {
        'session': run.name,
        'analysed': datetime.datetime.now().astimezone().isoformat(timespec='seconds'),
        'sample_rate_hz': round(1.0 / run.dt, 3),
        'note': 'Identified from one run. Starting points for tuning: check the fit_pct of each '
                'model before using it, and confirm on more runs.',
        'wheel_actuator': {'pooled': wheels['pooled'], 'per_wheel': wheels['per_wheel'],
                           'current': {k: current.get(k) for k in
                                       ('motor_tau_accel', 'motor_tau_decel', 'motor_dead_time',
                                        'wheel_at_rest_tolerance')}},
        'body_dynamics': body['axes'],
        'odometry_vs_localisation': odo,   # not a calibration, see report.md
        'suggested_parameters': sugg,
    }
    with open(out / 'model.yaml', 'w', encoding='utf-8') as fh:
        fh.write('# Written by analysis/analyze_run.py, see report.md\n')
        yaml.safe_dump(plain(model), fh, sort_keys=False, width=120)

    report = build_report(run, current, wheels, body, odo, sugg, loc, goals, track, flags, figs)
    (out / 'report.md').write_text(report, encoding='utf-8')
    adopt(out, run.path)
    return run, out, flags


def adopt(out, session):
    """Run as root in the container: give the outputs to whoever owns the session."""
    if not hasattr(os, 'geteuid') or os.geteuid() != 0:
        return
    st = session.stat()
    if st.st_uid == 0:
        return
    for p in [out, *out.iterdir()]:
        try:
            os.chown(p, st.st_uid, st.st_gid)
        except OSError:
            pass


def build_report(run, current, wheels, body, odo, sugg, loc, goals, track, flags, figs):
    dur = float(run.wheels['t_rel'].iloc[-1]) if len(run.wheels) else 0.0
    L = [f'# Run analysis: {run.name}', '',
         f'{dur:.0f} s at {1 / run.dt:.0f} Hz, {loc["distance_m"]:.1f} m and '
         f'{math.degrees(loc["rotation_rad"]):.0f}° travelled, {len(goals)} goals.'
         + ('' if run.complete else ' **The session has no end record: the logger was killed, or is still running.**'),
         '']
    if run.dt > 0.05:
        L += ['> Sampled at 10 Hz: the motor time constants are only a few samples long. '
              'Record identification runs with `log_rate:=30.0`.', '']

    L += ['## Findings', '']
    any_flag = False
    for section, items in flags.items():
        if items:
            any_flag = True
            L += [f'**{section}**', ''] + [f'- {i}' for i in items] + ['']
    if not any_flag:
        L += ['Nothing outside the thresholds.', '']

    # ---------------- vehicle model
    L += ['## 1. Vehicle model', '', '### Wheel actuators (setpoint sent → measured)', '',
          'FOPDT: K e^(-θs)/(τs+1). Fit: 100 % perfect, 0 % no better than a constant.', '']
    rows = []
    for k in WHEELS:
        w = wheels['per_wheel'][k]
        fo = w['fopdt'] or {}
        st = w['startups']
        rows.append([k, f(w['corr']), f(w['sign_agreement'], '.0%'), f(fo.get('gain')), f(fo.get('tau'), '.2f', ' s'),
                     f(fo.get('dead_time'), '.2f', ' s'), f(fo.get('fit_pct'), '.0f', ' %'),
                     f'{st["count"]}', f(st['delay_median'], '.2f', ' s'), f(st['overshoot_max'], '.1f', 'x')])
    po = wheels['pooled']['fopdt'] or {}
    rows.append(['**all**', '', '', f(po.get('gain')), f(po.get('tau'), '.2f', ' s'),
                 f(po.get('dead_time'), '.2f', ' s'), f(po.get('fit_pct'), '.0f', ' %'), '', '', ''])
    L += [table(['wheel', 'corr', 'same sign', 'K', 'τ', 'θ', 'fit', 'starts', 'start delay', 'max overshoot'], rows), '']

    mm = wheels['pooled']['motor_model'] or {}
    used, excl = wheels['pooled']['wheels_used'], wheels['pooled']['wheels_excluded']
    L += ['### Controller motor model (`custom_controller` motor_* parameters)', '',
          f'One model for all wheels, fitted on {", ".join(used)}'
          + (f' ({", ".join(excl)} left out: they do not follow their setpoint).' if excl else '.'), '']
    if mm.get('at_grid_edge'):
        L += [f'> {", ".join(mm["at_grid_edge"])} ended at the edge of the search range: the true value may '
              'be outside it, or the model does not describe these wheels well.', '']
    L += [
          table(['', 'motor_tau_accel', 'motor_tau_decel', 'motor_dead_time', 'fit'], [
              ['current', f(current.get('motor_tau_accel')), f(current.get('motor_tau_decel')),
               f(current.get('motor_dead_time')), f(wheels['pooled']['current_model_fit_pct'], '.0f', ' %')],
              ['fitted', f(mm.get('motor_tau_accel')), f(mm.get('motor_tau_decel')),
               f(mm.get('motor_dead_time')), f(mm.get('fit_pct'), '.0f', ' %')]]), '']
    if figs.get('wheels'):
        L += [f'![wheels]({figs["wheels"]})', '', f'![startups]({figs["startups"]})', '']

    if body['axes']:
        rows = [[a, f(v.get('gain')), f(v.get('tau'), '.2f', ' s'), f(v.get('dead_time'), '.2f', ' s'),
                 f(v.get('fit_pct'), '.0f', ' %')] for a, v in body['axes'].items() if v]
        L += ['### Body velocity (command → wheel encoders)', '',
              'The plant the position controller drives, before slip.', '',
              table(['axis', 'K', 'τ', 'θ', 'fit'], rows), '']
        if figs.get('body'):
            L += [f'![body]({figs["body"]})', '']

    if odo:
        rows = [[a, f(odo[a]['scale'], '.3f'), odo[a]['n'], odo[a].get('outliers', 0), f(odo[a]['r2'])]
                for a in ('x', 'y', 'yaw')]
        L += ['### Wheel odometry vs localisation', '',
              f'Displacement over {odo["window_s"]:.0f} s windows, in the body frame: localisation = scale × wheel odometry. '
              '**This is not a calibration.** AMCL moves its particles with the same odometry, so a scale near 1 '
              'only says localisation followed it (on a stand it does, while the robot never moves). Wheel radius, '
              'chassis size and strafe gain need a ground truth, e.g. a straight run measured with a tape.', '',
              table(['axis', 'scale', 'windows', 'outliers', 'R²'], rows), '']
        if figs.get('odo'):
            L += [f'![odometry]({figs["odo"]})', '']

    if sugg:
        L += ['### Suggested parameters', '', 'Starting points implied by the wheel fits, not drop-in values.', '',
              '```yaml', yaml.safe_dump(plain(sugg), sort_keys=False).strip(), '```', '']

    # ---------------- navigation
    L += ['## 2. Localisation', '']
    c = loc['corrections']
    rows = [
        ['particle spread (rms)', f(loc['pf_spread']['median'], '.3f', ' m'), f(loc['pf_spread']['p95'], '.3f', ' m'), f(loc['pf_spread']['max'], '.3f', ' m')],
        ['particle std yaw', f(np.degrees(loc['pf_std_yaw']['median']), '.1f', '°'), f(np.degrees(loc['pf_std_yaw']['p95']), '.1f', '°'), f(np.degrees(loc['pf_std_yaw']['max']), '.1f', '°')],
        ['N_eff / N', f(loc['pf_neff_ratio']['median']), f(loc['pf_neff_ratio']['p95']), f(loc['pf_neff_ratio']['max'])],
        ['pose std xy', f(loc['pose_std_xy']['median'], '.3f', ' m'), f(loc['pose_std_xy']['p95'], '.3f', ' m'), f(loc['pose_std_xy']['max'], '.3f', ' m')],
        ['correction step', f(c['translation']['median'], '.3f', ' m'), f(c['translation']['p95'], '.3f', ' m'), f(c['translation']['max'], '.3f', ' m')],
        ['correction step yaw', f(np.degrees(c['rotation']['median']), '.1f', '°'), f(np.degrees(c['rotation']['p95']), '.1f', '°'), f(np.degrees(c['rotation']['max']), '.1f', '°')],
        ['time between filter updates', f(loc['filter_update_gap']['median'], '.2f', ' s'), f(loc['filter_update_gap']['p95'], '.2f', ' s'), f(loc['filter_update_gap']['max'], '.2f', ' s')],
        ['valid lidar beams', f(loc['scan_valid_frac']['median'], '.0%'), f(loc['scan_valid_frac']['p95'], '.0%'), f(loc['scan_valid_frac']['max'], '.0%')],
    ]
    L += [table(['', 'median', 'p95', 'max'], rows), '',
          f'{c["count"]} corrections larger than 2 cm / 1°, adding up to {c["sum_translation_m"]:.2f} m and '
          f'{math.degrees(c["sum_rotation_rad"]):.0f}° over {loc["distance_m"]:.1f} m travelled: '
          f'odometry drift ≈ {f(loc["odom_drift_pct"], ".0f", " %")} of distance, '
          f'{f(loc["odom_yaw_drift_deg_per_m"], ".1f", "°/m")} in heading. '
          f'Particle spread above 0.3 m for {loc["spread_over_0p3_s"]:.0f} s.', '']
    if figs.get('loc'):
        L += [f'![localization]({figs["loc"]})', '']

    L += ['## 3. Path following', '']
    rows = [[g['goal'], f(g['t_start'], '.0f', ' s'), f(g['path_len'], '.2f', ' m'),
             'reached' if g['reached'] else ('replaced' if g['aborted'] else 'not reached'),
             f(g['travel_s'], '.1f', ' s'), f(g['mean_speed'], '.2f', ' m/s'), f(g['align_s'], '.1f', ' s'),
             f(g['xte_rms'], '.3f', ' m'), f(g['xte_max'], '.3f', ' m'),
             f(g['final_pos_err'], '.3f', ' m'), f(math.degrees(g['final_yaw_err']) if np.isfinite(g['final_yaw_err']) else np.nan, '.1f', '°'),
             f(g['speed_limited_frac'], '.0%')] for g in goals]
    L += [table(['goal', 'start', 'path', 'result', 'travel', 'mean speed', 'align', 'xte rms', 'xte max',
                 'final pos err', 'final yaw err', 'at speed limit'], rows) if rows else 'No goals in this run.', '']
    rows = [[a, f(track[a]['rmse'], '.3f'), f(track[a]['ratio'])] for a in ('vx', 'vy', 'wz')]
    L += ['Body velocity tracking (command after the watchdog vs wheel encoders):', '',
          table(['axis', 'RMSE', 'median measured/commanded'], rows), '']
    if figs.get('traj'):
        L += [f'![trajectory]({figs["traj"]})', '', f'![control]({figs["ctl"]})', '']
    return '\n'.join(L)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('sessions', nargs='*', help='session folders or names under ros2_logs (default: latest)')
    ap.add_argument('--all', action='store_true', help='analyse every session in ros2_logs')
    ap.add_argument('--no-plots', action='store_true', help='skip the figures (faster)')
    args = ap.parse_args()

    for path in resolve_sessions(args.sessions, args.all):
        run, out, flags = analyse(path, make_plots=not args.no_plots)
        print(f'\n=== {run.name}  ->  {out / "report.md"}')
        n = 0
        for section, items in flags.items():
            for i in items:
                print(f'  [{section}] {i.replace("**", "")}')
                n += 1
        if not n:
            print('  no findings outside the thresholds')


if __name__ == '__main__':
    main()
