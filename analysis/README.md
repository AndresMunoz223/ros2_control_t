# analysis

Offline analysis of the runs that `agv_logging` records in `ros2_logs/`: a vehicle
model for control design and a diagnosis of localisation and path following.

```bash
python3 analysis/analyze_run.py                                 # ros2_logs/latest
python3 analysis/analyze_run.py 2026-12-09_15-02-49_navigation  # a given session
python3 analysis/analyze_run.py --all                           # every session
python3 analysis/analyze_run.py latest --no-plots               # numbers only, faster
```

Runs on the host or in the container (numpy, pandas, matplotlib and PyYAML; about
15 s per 2 min run on the Jetson). The results go next to the data:

```
ros2_logs/<session>/analysis/
├── report.md                  start here: findings first, then the tables and figures
├── model.yaml                 every identified parameter, plus suggested values
├── wheels_tracking.png        setpoint vs measured speed per wheel, with the fitted models
├── wheel_startups.png         every start from rest, normalised by the command
├── body_velocity.png          body command vs body velocity from the encoders
├── odometry_vs_localisation.png  wheel odometry vs localisation, per body axis
├── trajectory.png             robot path, uncorrected odometry, goals, particle spread
├── localization.png           spread, covariance, corrections, lidar
└── control.png                cross-track error, PID errors and outputs, commands
```

The `latest` symlink points at the session being recorded while the robot is up.
Pass a session name to analyse a finished one.

## What it computes

**Vehicle model** (`agv_analysis/vehicle_model.py`)

* **Wheel actuators**, setpoint sent to the MCU → measured speed, per wheel:
  * a first order plus dead time model K e^(-θs)/(τs+1);
  * the exact dead band + asymmetric lag model `custom_controller` uses for its
    odometry. The fit gives `motor_tau_accel`, `motor_tau_decel` and
    `motor_dead_time`, and the report shows how well the current values fit.
    This model is fitted only on wheels that follow their setpoint
    (corr ≥ 0.8, fit ≥ 50 %), so a faulty wheel can't distort it;
  * start-up events (commands of 1 rad/s or more from rest): delay until the
    wheel reaches half the command, overshoot, and starts in the wrong direction.
* **Body dynamics**: body velocity command → body velocity from the encoders,
  as a FOPDT per axis. This is the plant the position controller drives.
* **Wheel odometry vs localisation**: `map→base_link` against `odom→base_link`
  over 2 s windows, per body axis. **Not a calibration**: AMCL moves its
  particles with the same odometry, so agreement doesn't prove the odometry
  right. On a stand, with the robot not moving, the two agreed within a few
  percent. Only large disagreement is reported. Wheel radius, chassis size and
  strafe gain need a ground truth, such as a straight run measured with a tape.

**Navigation** (`agv_analysis/navigation.py`)

* **Localisation**: particle spread and N_eff, pose covariance, every
  `map→odom` correction step (size, and total against distance travelled, an
  estimate of odometry drift), lidar gaps and valid beams, stale TF.
* **Path following**, per goal: reached / replaced / not reached, travel and
  alignment time, mean speed, cross-track error, final position and heading
  error, and how often the speed limit was active. Also body velocity tracking
  and 700 ms command-watchdog stops.

## Reading the numbers

* **fit %**: 100 is perfect, 0 is no better than a constant (MATLAB's `compare`).
  Below about 50 % the model doesn't describe that wheel or axis; check why
  before using the parameters.
* **Suggested parameters are starting points.** They come from one run. Confirm them across
  runs before changing the config. They cover the wheel motor model only.
* **10 Hz** is coarse for motor time constants of 0.2–0.5 s. Record
  identification runs with `log_rate:=30.0`. Runs on a stand isolate the
  motors from the floor: good for the wheel model, meaningless for anything
  measured through localisation.
* Thresholds for the findings are at the top of each `*_flags` function in
  `analyze_run.py`. The position controller limits (0.2 m/s, 0.3 rad/s, 0.08 m,
  0.05 rad, strafe gain 1.8) are copied in `POS_CTRL` there: update them if you
  change them in the controller.
