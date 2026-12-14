# agv_logging

Records the robot's state to CSV for vehicle model identification,
localization debugging and control tuning. The `data_logger` node samples the
newest value of every signal at a fixed rate (10 Hz by default) and writes
one row per tick.

It is started by `agv_hwi_navigation.launch.xml` and `agv_hwi_mapping.launch.xml`:

```bash
ros2 launch agv_bringup agv_hwi_navigation.launch.xml                  # logs at 10 Hz
ros2 launch agv_bringup agv_hwi_navigation.launch.xml log_rate:=30.0   # every controller cycle
ros2 launch agv_bringup agv_hwi_navigation.launch.xml log_data:=false  # no logging
```

## Where the data comes from

| Source | Topic | What it adds |
|---|---|---|
| `agv_hardware_interface` → `joint_state_broadcaster` | `/dynamic_joint_states` | measured wheel speed and position, the setpoint actually sent to the MCU (rounded to integer RPM), MCU feedback health (`mcu/*` state interfaces) |
| `custom_controller` (`agv_forward_controller`) | `/custom_controller/controller_state` | wheel and body references after the command watchdog, measured acceleration, motor model (dead band + lag) output |
| `position_controller` | `/position_controller/controller_state` | lookahead target, PID inputs and outputs |
| AMCL / slam_toolbox | `/particle_cloud`, `/amcl_pose` (`/pose` while mapping) | particle spread, pose covariance |
| TF | `/tf` | `map→odom`, `odom→base_link`, `map→base_link` |
| others | `/agv/cmd_vel`, `/odom`, `/scan`, `/path`, `/goal_pose`, `/initialpose`, `/system_enable`, `/stop_signal`, `/pose_controller_flag` | |

Both `controller_state` topics use `control_msgs/MultiDOFStateStamped`, the
message `pid_controller` publishes, so they also plot directly in rqt / PlotJuggler.

## Output

```
ros2_logs/                       next to src/; $AGV_LOG_DIR or log_dir override it
├── latest -> 2026-12-09_14-03-22_navigation
└── 2026-12-09_14-03-22_navigation/
    ├── wheels.csv          vehicle model identification
    ├── tf.csv              transforms
    ├── localization.csv    particle spread, pose covariance, lidar
    ├── control.csv         position controller, path tracking
    ├── session.yaml        rate, topics, frames, joints; on exit end time and message counts
    ├── params.yaml         parameters of the running nodes at start-up
    └── git.diff            commit, status and uncommitted diff: the hard-coded gains live here
```

Run in the container (as root), the files are handed to the owner of the
workspace so they can be deleted from the host without sudo.

### Conventions

* All values are SI: m, rad, s, m/s, rad/s. **Wheel speeds are rad/s, not RPM**
  (1 RPM = 0.1047 rad/s).
* Wheel order and prefixes: `fl` front left, `fr` front right, `rr` rear right, `rl` rear left.
* An empty cell means no data. Continuous streams (joint states, controller
  states, `cmd_vel`, `odom`) go blank once older than `stale_after_s` (1 s)
  instead of repeating the last value.
* `*_age` is how old the sample is at the tick, in seconds, from when the
  logger received it (TF: from its header stamp). AMCL stamps `map→odom`
  `transform_tolerance` (1 s) into the future, so `map_odom_age` sits near -1 s.
* `*_updates` / `*_n` (non-cumulative): messages received since the previous tick.
  `pf_updates = 0` means the filter did not update, normally because the robot did not
  move `update_min_d` / `update_min_a`.
* Every file starts with `tick, t, t_rel`: tick number (the join key across files),
  ROS time [s] and seconds since the first tick.

### wheels.csv

| Column | Meaning |
|---|---|
| `cmd_vx, cmd_vy, cmd_wz` | last `/agv/cmd_vel` as received (body frame) |
| `cmd_age`, `cmd_n` | its age, messages since the previous tick |
| `ref_vx, ref_vy, ref_wz` | body command the controller applied; zero when its 700 ms watchdog fired |
| `meas_vx, meas_vy, meas_wz` | body velocity from the measured wheel speeds through the kinematics |
| `odom_vx, odom_vy, odom_wz` | the `/odom` twist the odometry integrates: the measured wheel speeds through the kinematics (the motor model prediction with `open_loop: true`) |
| `<w>_ref` | wheel speed the controller commanded |
| `<w>_sent` | setpoint written to the MCU, rounded to integer RPM. Lags `_ref` by one controller cycle. The firmware then clamps to ±81 RPM (8.48 rad/s) |
| `<w>_meas` | measured wheel speed (encoders); 0 while `mcu_ok` = 0 |
| `<w>_acc` | measured wheel acceleration, finite difference at the controller rate [rad/s²] |
| `<w>_filt` | the controller's motor model (dead band + first order lag) run on `<w>_ref`: what the motors should do, to compare with `<w>_meas`. Logs recorded before 2026-12-09 15:30 ran it on the measurement instead |
| `<w>_pos` | integrated wheel angle [rad] |
| `mcu_ok` | 1 while encoder frames arrive within 250 ms |
| `mcu_age` | time since the last encoder frame |
| `mcu_frames` | encoder frames received (cumulative; ~30 per second when healthy) |
| `mcu_rejected`, `mcu_unparsed`, `mcu_serial_err` | cumulative: setpoints the MCU answered `ERR` to, lines that were neither, serial read/write exceptions |
| `ctrl_dt` | controller period |
| `ctrl_age`, `js_age`, `odom_age` | sample ages |

### tf.csv

`map_odom_*` (AMCL / slam correction), `odom_base_*` (wheel odometry) and
`map_base_*` (the robot pose everything else uses), each with `_x, _y, _yaw, _age`.
Steps in `map_odom_*` are localization corrections.

### localization.csv

| Column | Meaning |
|---|---|
| `pf_n`, `pf_neff`, `pf_wmax` | particles, effective sample size 1/Σw², largest normalised weight |
| `pf_x, pf_y, pf_yaw` | weighted mean of the cloud |
| `pf_std_x, pf_std_y, pf_std_yaw`, `pf_cov_xy` | weighted spread; yaw is circular, sqrt(-2 ln R) |
| `pf_sigma_major, pf_sigma_minor`, `pf_ellipse_angle` | 1σ axes and heading of the xy covariance ellipse |
| `pf_spread` | sqrt(var_x + var_y): rms distance of the particles from their mean |
| `pf_age`, `pf_updates` | |
| `pose_x, pose_y, pose_yaw` | `/amcl_pose` (mapping: slam_toolbox `/pose`) |
| `pose_std_x, pose_std_y, pose_std_yaw`, `pose_cov_xy` | from its covariance |
| `pose_age`, `pose_updates` | |
| `scan_n, scan_valid` | beams in the last scan, beams inside [range_min, range_max] |
| `scan_min, scan_mean` | of the valid beams |
| `scan_age`, `scan_updates` | |
| `initialpose_n` | cumulative `/initialpose` messages (manual re-localisations from rviz) |

The particle columns stay empty while mapping: slam_toolbox is graph based and
has no particles; use the `pose_*` covariance instead.

### control.csv

| Column | Meaning |
|---|---|
| `enable`, `pose_flag` | last `/system_enable`, `/pose_controller_flag` |
| `stop_n` | cumulative `/stop_signal` messages |
| `goal_x, goal_y, goal_yaw`, `goal_age`, `goal_n` | last `/goal_pose`; `goal_n` cumulative |
| `path_n`, `path_len`, `path_end_x, path_end_y`, `path_age` | last `/path`: points, length, end point |
| `xte` | cross-track error from `map→base_link` to the path, positive = robot left of the path |
| `dist_to_end` | distance to the path's last point |
| `ctl_ref_{x,y,yaw}` | lookahead target the position controller is chasing (map frame). Yaw: the heading held since the path started, then the goal pose heading while aligning |
| `ctl_fb_{x,y,yaw}` | the pose it used |
| `ctl_err_{x,y,yaw}` | PID inputs [m, rad] |
| `ctl_out_{x,y,yaw}` | PID outputs, map frame, before the speed limit, the rotation into base_link and the strafe gain (the result is `cmd_*`) |
| `ctl_aligning` | 1 once in position at the end of the path, while turning to the goal heading |
| `ctl_idx`, `ctl_n_wp` | lookahead index, waypoints in the path |
| `ctl_dt`, `ctl_age` | |
| `cmd_vx, cmd_vy, cmd_wz`, `cmd_age` | as in wheels.csv |

## Loading

```python
import pandas as pd
d = 'ros2_logs/latest/'
w = pd.read_csv(d + 'wheels.csv')
run = w.merge(pd.read_csv(d + 'tf.csv'), on=['tick', 't', 't_rel'])
```

## Size

Roughly 25 MB per hour at 10 Hz across the four files.
