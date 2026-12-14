"""Data logger for the AGV.

Samples the newest value of every signal it listens to on a fixed timer
(10 Hz by default) and appends one row per tick to four CSV files in a
per-run folder, <workspace>/ros2_logs/<YYYY-mm-dd_HH-MM-SS>[_tag]/:

  wheels.csv        vehicle model identification: body and wheel commands,
                    setpoints sent to the MCU, measured and filtered wheel
                    speeds, MCU feedback health
  tf.csv            map->odom, odom->base_link and map->base_link
  localization.csv  AMCL particle cloud spread, pose covariance, lidar health
  control.csv       position controller internals, path tracking error, goals

plus session.yaml (run metadata), params.yaml (parameters of the running
nodes) and git.diff (uncommitted changes, which is where the hard-coded
controller gains live). All four CSVs share the `tick` column, so they join
row for row. Values are SI (m, rad, s, m/s, rad/s); an empty cell means no
data. README.md lists every column.
"""

import csv
import datetime
import math
import os
import socket
import subprocess
from pathlib import Path

import numpy as np
import yaml

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.time import Time
from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from rcl_interfaces.srv import GetParameters, ListParameters

from tf2_ros import Buffer, TransformException, TransformListener

from control_msgs.msg import DynamicJointState, MultiDOFStateStamped
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.msg import ParticleCloud
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as PathMsg
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

from agv_logging.spread import (particle_spread, path_length, path_tracking_errors,
                                pose_covariance_stats, yaw_from_quaternion)

# Hardware diagnostics exported by agv_hardware_interface as mcu/<interface>
MCU_COLUMNS = (
    ('feedback_ok', 'mcu_ok'),
    ('feedback_age', 'mcu_age'),
    ('frames_rx', 'mcu_frames'),
    ('frames_rejected', 'mcu_rejected'),
    ('unparsed_lines', 'mcu_unparsed'),
    ('serial_errors', 'mcu_serial_err'),
)
MCU_COUNTERS = {'mcu_frames', 'mcu_rejected', 'mcu_unparsed', 'mcu_serial_err'}

TOPIC_DEFAULTS = {
    'dynamic_joint_states': '/dynamic_joint_states',
    'wheel_controller_state': '/custom_controller/controller_state',
    'position_controller_state': '/position_controller/controller_state',
    'cmd_vel': '/agv/cmd_vel',
    'odom': '/odom',
    'particle_cloud': '/particle_cloud',
    'pose': '/amcl_pose',
    'scan': '/scan',
    'path': '/path',
    'goal_pose': '/goal_pose',
    'initial_pose': '/initialpose',
    'system_enable': '/system_enable',
    'stop_signal': '/stop_signal',
    'pose_controller_flag': '/pose_controller_flag',
}

HEAD = ['tick', 't', 't_rel']
POSE_AXES = ('x', 'y', 'yaw')
BODY_AXES = ('vx', 'vy', 'wz')


def wheels_columns(labels):
    cols = HEAD + ['cmd_vx', 'cmd_vy', 'cmd_wz', 'cmd_age', 'cmd_n']
    cols += [f'ref_{a}' for a in BODY_AXES]
    cols += [f'meas_{a}' for a in BODY_AXES]
    cols += [f'odom_{a}' for a in BODY_AXES]
    for w in labels:
        cols += [f'{w}_ref', f'{w}_sent', f'{w}_meas', f'{w}_acc', f'{w}_filt', f'{w}_pos']
    cols += [col for _, col in MCU_COLUMNS]
    cols += ['ctrl_dt', 'ctrl_age', 'js_age', 'odom_age']
    return cols


TF_PAIRS = ('map_odom', 'odom_base', 'map_base')
TF_COLUMNS = HEAD + [f'{k}_{f}' for k in TF_PAIRS for f in ('x', 'y', 'yaw', 'age')]

PF_STATS = ('n', 'neff', 'wmax', 'x', 'y', 'yaw', 'std_x', 'std_y', 'std_yaw', 'cov_xy',
            'sigma_major', 'sigma_minor', 'ellipse_angle', 'spread')
LOCALIZATION_COLUMNS = (
    HEAD
    + [f'pf_{s}' for s in PF_STATS] + ['pf_age', 'pf_updates']
    + ['pose_x', 'pose_y', 'pose_yaw', 'pose_std_x', 'pose_std_y', 'pose_std_yaw',
       'pose_cov_xy', 'pose_age', 'pose_updates']
    + ['scan_n', 'scan_valid', 'scan_min', 'scan_mean', 'scan_age', 'scan_updates']
    + ['initialpose_n']
)

CONTROL_COLUMNS = (
    HEAD
    + ['enable', 'pose_flag', 'stop_n']
    + ['goal_x', 'goal_y', 'goal_yaw', 'goal_age', 'goal_n']
    + ['path_n', 'path_len', 'path_end_x', 'path_end_y', 'path_age']
    + ['xte', 'dist_to_end']
    + [f'ctl_{f}_{a}' for f in ('ref', 'fb', 'err', 'out') for a in POSE_AXES]
    + ['ctl_aligning', 'ctl_idx', 'ctl_n_wp', 'ctl_dt', 'ctl_age']
    + ['cmd_vx', 'cmd_vy', 'cmd_wz', 'cmd_age']
)


def _fmt(value):
    """CSV cell: blank for missing/NaN, 7 significant digits for floats."""
    if value is None:
        return ''
    if isinstance(value, (bool, np.bool_)):
        return '1' if value else '0'
    if isinstance(value, (int, np.integer)):
        return str(int(value))
    if isinstance(value, (float, np.floating)):
        if math.isnan(value):
            return ''
        if math.isinf(value):
            return 'inf' if value > 0 else '-inf'
        return f'{value + 0.0:.7g}'   # + 0.0 turns -0.0 into 0
    return str(value)


class _YamlDumper(yaml.SafeDumper):
    """Block style mappings, one-line lists: readable and still diffable."""


_YamlDumper.add_representer(
    list, lambda dumper, data: dumper.represent_sequence(
        'tag:yaml.org,2002:seq', data, flow_style=True))


def _seconds(duration):
    return duration.nanoseconds * 1e-9


def find_workspace_root(start):
    """First directory at or above `start` holding both src/ and install/."""
    for path in [start, *start.parents]:
        if (path / 'src').is_dir() and (path / 'install').is_dir():
            return path
    return None


def _param_value(value):
    """rcl_interfaces/ParameterValue -> plain Python, for the YAML snapshot."""
    t = value.type
    if t == ParameterType.PARAMETER_BOOL:
        return value.bool_value
    if t == ParameterType.PARAMETER_INTEGER:
        return value.integer_value
    if t == ParameterType.PARAMETER_DOUBLE:
        return value.double_value
    if t == ParameterType.PARAMETER_STRING:
        return value.string_value
    if t == ParameterType.PARAMETER_BYTE_ARRAY:
        return [int.from_bytes(b, 'little') if isinstance(b, bytes) else int(b)
                for b in value.byte_array_value]
    if t == ParameterType.PARAMETER_BOOL_ARRAY:
        return [bool(v) for v in value.bool_array_value]
    if t == ParameterType.PARAMETER_INTEGER_ARRAY:
        return [int(v) for v in value.integer_array_value]
    if t == ParameterType.PARAMETER_DOUBLE_ARRAY:
        return [float(v) for v in value.double_array_value]
    if t == ParameterType.PARAMETER_STRING_ARRAY:
        return list(value.string_array_value)
    return None


class Latest:
    """Newest message on one topic, when it arrived, and how many arrived."""

    __slots__ = ('topic', 'msg', 'received', 'since_tick', 'total')

    def __init__(self, topic):
        self.topic = topic
        self.msg = None
        self.received = None
        self.since_tick = 0
        self.total = 0

    def put(self, msg, now):
        self.msg = msg
        self.received = now
        self.since_tick += 1
        self.total += 1

    def age(self, now):
        return None if self.received is None else _seconds(now - self.received)

    def fresh(self, now, max_age):
        """The message, or None if there is none or it is older than max_age."""
        age = self.age(now)
        return self.msg if age is not None and age <= max_age else None

    def take_count(self):
        n, self.since_tick = self.since_tick, 0
        return n


class CsvTable:
    """One CSV file with a fixed header; rows are dicts, absent keys are left blank."""

    def __init__(self, path, columns):
        self.path = path
        self.columns = list(columns)
        self._file = open(path, 'w', newline='', encoding='utf-8')
        self._writer = csv.writer(self._file)
        self._writer.writerow(self.columns)

    def write(self, row):
        self._writer.writerow([_fmt(row.get(c)) for c in self.columns])

    def flush(self):
        if not self._file.closed:
            self._file.flush()

    def close(self):
        if not self._file.closed:
            self._file.close()


class DataLogger(Node):

    def __init__(self):
        super().__init__('data_logger')

        any_type = ParameterDescriptor(dynamic_typing=True)
        self.rate_hz = float(self.declare_parameter('rate_hz', 10.0, any_type).value)
        log_dir = self.declare_parameter('log_dir', '').value
        tag = self.declare_parameter('session_tag', '').value
        self.flush_period = float(self.declare_parameter('flush_period_s', 1.0, any_type).value)
        self.stale_after = float(self.declare_parameter('stale_after_s', 1.0, any_type).value)
        self.joints = list(self.declare_parameter(
            'joints', ['front_left_wheel_joint', 'front_right_wheel_joint',
                       'rear_right_wheel_joint', 'rear_left_wheel_joint']).value)
        self.labels = list(self.declare_parameter('wheel_labels', ['fl', 'fr', 'rr', 'rl']).value)
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        pose_latched = self.declare_parameter('pose_transient_local', True).value
        self.param_nodes = list(self.declare_parameter(
            'param_nodes', ['/controller_manager', '/custom_controller', '/amcl',
                            '/slam_toolbox', '/position_controller', '/gbfs_node']).value)
        self.param_timeout = float(self.declare_parameter(
            'param_snapshot_timeout_s', 60.0, any_type).value)
        self.topics = {key: self.declare_parameter(f'topics.{key}', default).value
                       for key, default in TOPIC_DEFAULTS.items()}

        if self.rate_hz <= 0.0:
            raise ValueError(f'rate_hz must be > 0, got {self.rate_hz}')
        if len(self.labels) != len(self.joints):
            raise ValueError('wheel_labels and joints must have the same length')

        # --- output folder ---------------------------------------------------
        self.workspace = find_workspace_root(self._package_prefix()) \
            or find_workspace_root(Path.cwd())
        if log_dir:
            root = Path(log_dir).expanduser()
        elif os.environ.get('AGV_LOG_DIR'):
            root = Path(os.environ['AGV_LOG_DIR']).expanduser()
        else:
            root = (self.workspace or Path.cwd()) / 'ros2_logs'
        self._owner = self._pick_owner(root)
        self.session_dir = self._make_session_dir(root, tag)
        self.started_wall = datetime.datetime.now().astimezone()

        self.tables = {
            'wheels': CsvTable(self.session_dir / 'wheels.csv', wheels_columns(self.labels)),
            'tf': CsvTable(self.session_dir / 'tf.csv', TF_COLUMNS),
            'localization': CsvTable(self.session_dir / 'localization.csv', LOCALIZATION_COLUMNS),
            'control': CsvTable(self.session_dir / 'control.csv', CONTROL_COLUMNS),
        }
        for table in self.tables.values():
            self._adopt(table.path)

        self._write_session(ended=False)
        self._write_git_snapshot()

        # --- inputs ------------------------------------------------------------
        # Best effort matches both reliable and best-effort publishers, and never
        # makes a publisher wait on the logger.
        sensor = qos_profile_sensor_data
        reliable = QoSProfile(depth=10)
        pose_qos = QoSProfile(
            depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
            durability=(QoSDurabilityPolicy.TRANSIENT_LOCAL if pose_latched
                        else QoSDurabilityPolicy.VOLATILE))

        self.joint_states = self._subscribe(DynamicJointState, 'dynamic_joint_states', sensor)
        self.wheel_ctrl = self._subscribe(MultiDOFStateStamped, 'wheel_controller_state', sensor)
        self.pos_ctrl = self._subscribe(MultiDOFStateStamped, 'position_controller_state', reliable)
        self.cmd_vel = self._subscribe(Twist, 'cmd_vel', reliable)
        self.odom = self._subscribe(Odometry, 'odom', sensor)
        self.particles = self._subscribe(ParticleCloud, 'particle_cloud', sensor)
        self.pose = self._subscribe(PoseWithCovarianceStamped, 'pose', pose_qos)
        self.scan = self._subscribe(LaserScan, 'scan', sensor)
        self.path = self._subscribe(PathMsg, 'path', reliable)
        self.goal = self._subscribe(PoseStamped, 'goal_pose', reliable)
        self.initial_pose = self._subscribe(PoseWithCovarianceStamped, 'initial_pose', reliable)
        self.enable = self._subscribe(Bool, 'system_enable', reliable)
        self.stop = self._subscribe(Bool, 'stop_signal', reliable)
        self.pose_flag = self._subscribe(Bool, 'pose_controller_flag', reliable)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_pairs = (
            ('map_odom', self.map_frame, self.odom_frame),
            ('odom_base', self.odom_frame, self.base_frame),
            ('map_base', self.map_frame, self.base_frame),
        )

        # Derived values cached until their source publishes again
        self._pf_stats = {}
        self._scan_stats = {}
        self._path_xy = None

        # --- parameter snapshot ------------------------------------------------
        self._params = {}
        self._param_pending = set()
        self._param_clients = {}
        self._param_started = self.get_clock().now()
        self._param_timer = self.create_timer(2.0, self._snapshot_params)

        # --- sampling ----------------------------------------------------------
        self._tick = 0
        self._t0 = None
        self._last_flush = None
        self._closed = False
        self._silence_check_tick = int(round(5.0 * self.rate_hz))
        self.create_timer(1.0 / self.rate_hz, self._on_tick)

        self.get_logger().info(
            f'Logging at {self.rate_hz:g} Hz to {self.session_dir}')

    # ------------------------------------------------------------------ setup

    @staticmethod
    def _package_prefix():
        try:
            from ament_index_python.packages import get_package_prefix
            return Path(get_package_prefix('agv_logging'))
        except Exception:
            return Path(__file__).resolve().parent

    @staticmethod
    def _pick_owner(root):
        """Run as root in the container: hand new files to whoever owns the workspace."""
        if not hasattr(os, 'geteuid') or os.geteuid() != 0:
            return None
        for path in (root, *root.parents):
            if path.exists():
                st = path.stat()
                return (st.st_uid, st.st_gid) if st.st_uid != 0 else None
        return None

    def _adopt(self, path):
        if self._owner is not None:
            try:
                os.chown(path, *self._owner, follow_symlinks=False)
            except OSError:
                pass

    def _make_session_dir(self, root, tag):
        if not root.exists():
            root.mkdir(parents=True, exist_ok=True)
            self._adopt(root)
        stem = datetime.datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
        if tag:
            stem += f'_{tag}'
        for i in range(100):
            path = root / (stem if i == 0 else f'{stem}_{i}')
            try:
                path.mkdir()
            except FileExistsError:
                continue
            self._adopt(path)
            self._point_latest(root, path)
            return path
        raise RuntimeError(f'could not create a session folder under {root}')

    def _point_latest(self, root, path):
        """ros2_logs/latest -> the newest session, swapped atomically."""
        tmp = root / f'.latest.{os.getpid()}'
        try:
            if tmp.is_symlink():
                tmp.unlink()
            os.symlink(path.name, tmp)
            os.replace(tmp, root / 'latest')
            self._adopt(root / 'latest')
        except OSError:
            try:
                tmp.unlink()
            except OSError:
                pass

    def _subscribe(self, msg_type, key, qos):
        topic = self.topics[key]
        latest = Latest(topic)
        self.create_subscription(
            msg_type, topic, lambda msg: latest.put(msg, self.get_clock().now()), qos)
        return latest

    def _write_yaml(self, name, data, header=''):
        path = self.session_dir / name
        with open(path, 'w', encoding='utf-8') as f:
            if header:
                f.write(header)
            yaml.dump(data, f, Dumper=_YamlDumper, sort_keys=False,
                      default_flow_style=False, width=120)
        self._adopt(path)

    def _write_session(self, ended):
        info = {
            'session': self.session_dir.name,
            'started': self.started_wall.isoformat(timespec='seconds'),
            'host': socket.gethostname(),
            'rate_hz': self.rate_hz,
            'stale_after_s': self.stale_after,
            'use_sim_time': bool(self.get_parameter('use_sim_time').value),
            'workspace': str(self.workspace) if self.workspace else None,
            'frames': {'map': self.map_frame, 'odom': self.odom_frame, 'base': self.base_frame},
            'joints': dict(zip(self.labels, self.joints)),
            'topics': dict(self.topics),
            'files': {
                'wheels.csv': 'vehicle model identification: commands, setpoints, wheel speeds',
                'tf.csv': 'map->odom, odom->base_link, map->base_link',
                'localization.csv': 'particle cloud spread, pose covariance, lidar health',
                'control.csv': 'position controller internals, path tracking error',
                'params.yaml': 'parameters of the running nodes',
                'git.diff': 'uncommitted changes in the workspace (if any)',
            },
        }
        if ended:
            info['ended'] = datetime.datetime.now().astimezone().isoformat(timespec='seconds')
            info['ticks'] = self._tick
            info['message_counts'] = {
                latest.topic: latest.total for latest in (
                    self.joint_states, self.wheel_ctrl, self.pos_ctrl, self.cmd_vel, self.odom,
                    self.particles, self.pose, self.scan, self.path, self.goal,
                    self.initial_pose, self.enable, self.stop, self.pose_flag)}
        self._write_yaml('session.yaml', info)

    def _git(self, *args):
        result = subprocess.run(
            ['git', '-c', f'safe.directory={self.workspace}', '-C', str(self.workspace), *args],
            capture_output=True, text=True, timeout=10)
        return result.stdout if result.returncode == 0 else None

    def _write_git_snapshot(self):
        """Commit, status and diff of the workspace: the gains that are not parameters live here."""
        if self.workspace is None or not (self.workspace / '.git').exists():
            return
        try:
            commit = self._git('rev-parse', 'HEAD')
            branch = self._git('rev-parse', '--abbrev-ref', 'HEAD')
            status = self._git('status', '--porcelain') or ''
            diff = self._git('diff', 'HEAD') or ''
        except (OSError, subprocess.SubprocessError) as exc:
            self.get_logger().warn(f'git snapshot skipped: {exc}')
            return
        header = [
            f'# commit: {(commit or "?").strip()}',
            f'# branch: {(branch or "?").strip()}',
            '# git status --porcelain:',
            *[f'#   {line}' for line in status.splitlines()],
            '',
        ]
        if len(diff) > 2_000_000:
            diff = '# diff larger than 2 MB, not stored\n'
        path = self.session_dir / 'git.diff'
        with open(path, 'w', encoding='utf-8') as f:
            f.write('\n'.join(header) + '\n' + diff)
        self._adopt(path)

    # --------------------------------------------------------- param snapshot

    def _snapshot_params(self):
        for name in self.param_nodes:
            if name in self._params or name in self._param_pending:
                continue
            clients = self._param_clients.get(name)
            if clients is None:
                clients = (self.create_client(ListParameters, f'{name}/list_parameters'),
                           self.create_client(GetParameters, f'{name}/get_parameters'))
                self._param_clients[name] = clients
            if not (clients[0].service_is_ready() and clients[1].service_is_ready()):
                continue
            self._param_pending.add(name)
            future = clients[0].call_async(ListParameters.Request())
            future.add_done_callback(lambda f, n=name: self._on_param_names(n, f))

        done = all(n in self._params for n in self.param_nodes)
        timed_out = _seconds(self.get_clock().now() - self._param_started) > self.param_timeout
        if done or timed_out:
            self._param_timer.cancel()
            for list_client, get_client in self._param_clients.values():
                self.destroy_client(list_client)
                self.destroy_client(get_client)
            self._param_clients.clear()
            self._write_params()

    def _on_param_names(self, name, future):
        try:
            names = list(future.result().result.names)
            request = GetParameters.Request(names=names)
            get_future = self._param_clients[name][1].call_async(request)
        except Exception as exc:
            self.get_logger().debug(f'list_parameters on {name} failed: {exc!r}')
            self._param_pending.discard(name)
            return
        get_future.add_done_callback(lambda f: self._on_param_values(name, names, f))

    def _on_param_values(self, name, names, future):
        self._param_pending.discard(name)
        try:
            values = future.result().values
        except Exception as exc:
            self.get_logger().debug(f'get_parameters on {name} failed: {exc!r}')
            return
        self._params[name] = {'ros__parameters': {
            n: _param_value(v) for n, v in sorted(zip(names, values))}}
        self._write_params()

    def _write_params(self):
        missing = [n for n in self.param_nodes if n not in self._params]
        header = (f'# Parameters of the running nodes, read by agv_logging at '
                  f'{datetime.datetime.now().astimezone().isoformat(timespec="seconds")}.\n'
                  f'# Not found (not running in this launch): {missing or "none"}\n')
        self._write_yaml('params.yaml', self._params, header)

    # --------------------------------------------------------------- sampling

    def _on_tick(self):
        if self._closed:
            return
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        if self._t0 is None:
            self._t0 = t
            self._last_flush = t
        self._tick += 1
        head = {'tick': self._tick, 't': f'{t:.3f}', 't_rel': f'{t - self._t0:.3f}'}

        try:
            cmd = self._cmd_columns(now)
            tf_row, map_base = self._tf_row(now)
            self.tables['wheels'].write({**head, **cmd, **self._wheels_row(now)})
            self.tables['tf'].write({**head, **tf_row})
            self.tables['localization'].write({**head, **self._localization_row(now)})
            self.tables['control'].write({**head, **cmd, **self._control_row(now, map_base)})
        except Exception as exc:  # one bad sample must not end the recording
            self.get_logger().error(f'tick {self._tick} not logged: {exc!r}',
                                    throttle_duration_sec=5.0)

        if t - self._last_flush >= self.flush_period:
            self._last_flush = t
            for table in self.tables.values():
                table.flush()

        if self._tick == self._silence_check_tick:
            self._report_silent_topics()

    def _report_silent_topics(self):
        silent = [latest.topic for latest in (
            self.joint_states, self.wheel_ctrl, self.pos_ctrl, self.cmd_vel, self.odom,
            self.particles, self.pose, self.scan) if latest.total == 0]
        if silent:
            self.get_logger().warn(
                'No data yet on ' + ', '.join(silent) + ' (event-driven topics such as '
                '/particle_cloud only publish once the robot moves; their columns stay '
                'blank until then).')

    def _cmd_columns(self, now):
        row = {'cmd_age': self.cmd_vel.age(now), 'cmd_n': self.cmd_vel.take_count()}
        msg = self.cmd_vel.fresh(now, self.stale_after)
        if msg is not None:
            row.update(cmd_vx=msg.linear.x, cmd_vy=msg.linear.y, cmd_wz=msg.angular.z)
        return row

    def _wheels_row(self, now):
        row = {'js_age': self.joint_states.age(now),
               'ctrl_age': self.wheel_ctrl.age(now),
               'odom_age': self.odom.age(now)}

        # Hardware interface, through joint_state_broadcaster
        js = self.joint_states.fresh(now, self.stale_after)
        if js is not None:
            values = {}
            for joint, iv in zip(js.joint_names, js.interface_values):
                for iface, value in zip(iv.interface_names, iv.values):
                    values[(joint, iface)] = value
            for joint, w in zip(self.joints, self.labels):
                row[f'{w}_meas'] = values.get((joint, 'velocity'))
                row[f'{w}_sent'] = values.get((joint, 'velocity_cmd_sent'))
                row[f'{w}_pos'] = values.get((joint, 'position'))
            for iface, col in MCU_COLUMNS:
                value = values.get(('mcu', iface))
                if col in MCU_COUNTERS and value is not None and math.isfinite(value):
                    value = int(value)
                row[col] = value

        # Forward controller internals
        state = self.wheel_ctrl.fresh(now, self.stale_after)
        if state is not None:
            dofs = {d.name: d for d in state.dof_states}
            for joint, w in zip(self.joints, self.labels):
                d = dofs.get(joint)
                if d is not None:
                    row[f'{w}_ref'] = d.reference
                    row[f'{w}_acc'] = d.feedback_dot
                    row[f'{w}_filt'] = d.output
            for axis in BODY_AXES:
                d = dofs.get(f'body_{axis}')
                if d is not None:
                    row[f'ref_{axis}'] = d.reference
                    row[f'meas_{axis}'] = d.feedback
            if state.dof_states:
                row['ctrl_dt'] = state.dof_states[0].time_step

        odom = self.odom.fresh(now, self.stale_after)
        if odom is not None:
            tw = odom.twist.twist
            row.update(odom_vx=tw.linear.x, odom_vy=tw.linear.y, odom_wz=tw.angular.z)
        return row

    def _tf_row(self, now):
        row = {}
        map_base = None
        for key, target, source in self.tf_pairs:
            try:
                tf = self.tf_buffer.lookup_transform(target, source, Time())
            except TransformException:
                continue
            tr = tf.transform.translation
            q = tf.transform.rotation
            yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
            stamp = Time.from_msg(tf.header.stamp, clock_type=now.clock_type)
            row.update({f'{key}_x': tr.x, f'{key}_y': tr.y, f'{key}_yaw': yaw,
                        f'{key}_age': _seconds(now - stamp)})
            if key == 'map_base':
                map_base = (tr.x, tr.y, yaw)
        return row, map_base

    def _localization_row(self, now):
        row = {}

        updates = self.particles.take_count()
        cloud = self.particles.msg
        if updates and cloud is not None:
            if cloud.particles:
                arr = np.array([(p.pose.position.x, p.pose.position.y,
                                 p.pose.orientation.x, p.pose.orientation.y,
                                 p.pose.orientation.z, p.pose.orientation.w, p.weight)
                                for p in cloud.particles], dtype=float)
                qx, qy, qz, qw = arr[:, 2], arr[:, 3], arr[:, 4], arr[:, 5]
                yaws = np.arctan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
                stats = particle_spread(arr[:, 0], arr[:, 1], yaws, arr[:, 6])
            else:
                stats = {'n': 0}
            self._pf_stats = {f'pf_{k}': v for k, v in stats.items()}
        row.update(self._pf_stats)
        row['pf_age'] = self.particles.age(now)
        row['pf_updates'] = updates

        pose = self.pose.msg
        if pose is not None:
            p = pose.pose.pose
            row.update(pose_x=p.position.x, pose_y=p.position.y,
                       pose_yaw=yaw_from_quaternion(p.orientation.x, p.orientation.y,
                                                    p.orientation.z, p.orientation.w))
            row.update({f'pose_{k}': v for k, v in pose_covariance_stats(pose.pose.covariance).items()})
        row['pose_age'] = self.pose.age(now)
        row['pose_updates'] = self.pose.take_count()

        scans = self.scan.take_count()
        scan = self.scan.msg
        if scans and scan is not None:
            r = np.asarray(scan.ranges, dtype=float)
            valid = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max)
            self._scan_stats = {
                'scan_n': int(r.size),
                'scan_valid': int(valid.sum()),
                'scan_min': float(r[valid].min()) if valid.any() else None,
                'scan_mean': float(r[valid].mean()) if valid.any() else None,
            }
        row.update(self._scan_stats)
        row['scan_age'] = self.scan.age(now)
        row['scan_updates'] = scans

        row['initialpose_n'] = self.initial_pose.total
        return row

    def _control_row(self, now, map_base):
        row = {'stop_n': self.stop.total, 'goal_n': self.goal.total,
               'goal_age': self.goal.age(now), 'path_age': self.path.age(now),
               'ctl_age': self.pos_ctrl.age(now)}
        if self.enable.msg is not None:
            row['enable'] = bool(self.enable.msg.data)
        if self.pose_flag.msg is not None:
            row['pose_flag'] = bool(self.pose_flag.msg.data)

        goal = self.goal.msg
        if goal is not None:
            o = goal.pose.orientation
            row.update(goal_x=goal.pose.position.x, goal_y=goal.pose.position.y,
                       goal_yaw=yaw_from_quaternion(o.x, o.y, o.z, o.w))

        if self.path.take_count() and self.path.msg is not None:
            poses = self.path.msg.poses
            px = np.array([p.pose.position.x for p in poses], dtype=float)
            py = np.array([p.pose.position.y for p in poses], dtype=float)
            self._path_xy = (px, py, path_length(px, py))
        if self._path_xy is not None:
            px, py, length = self._path_xy
            row.update(path_n=int(px.size), path_len=length)
            if px.size:
                row.update(path_end_x=px[-1], path_end_y=py[-1])
            if map_base is not None and px.size:
                row['xte'], row['dist_to_end'] = path_tracking_errors(
                    px, py, map_base[0], map_base[1])

        state = self.pos_ctrl.fresh(now, self.stale_after)
        if state is not None:
            dofs = {d.name: d for d in state.dof_states}
            for axis in POSE_AXES:
                d = dofs.get(axis)
                if d is not None:
                    row.update({f'ctl_ref_{axis}': d.reference, f'ctl_fb_{axis}': d.feedback,
                                f'ctl_err_{axis}': d.error, f'ctl_out_{axis}': d.output})
            d = dofs.get('path_index')
            if d is not None:
                row.update(ctl_idx=d.feedback, ctl_n_wp=d.reference, ctl_aligning=int(d.output))
            if state.dof_states:
                row['ctl_dt'] = state.dof_states[0].time_step
        return row

    # --------------------------------------------------------------- shutdown

    def close(self):
        if self._closed:
            return
        self._closed = True
        for table in self.tables.values():
            table.close()
        try:
            self._write_session(ended=True)
            if self._params:
                self._write_params()
        except OSError as exc:
            self._say(f'could not finalise {self.session_dir}: {exc}', error=True)
        self._say(f'{self._tick} samples written to {self.session_dir}')

    def _say(self, text, error=False):
        """Log, or print once Ctrl-C has shut the context down and rosout is gone."""
        if self.context.ok():
            (self.get_logger().error if error else self.get_logger().info)(text)
        else:
            print(f'[data_logger] {text}', flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = DataLogger()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
