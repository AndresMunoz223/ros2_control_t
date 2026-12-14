"""Loading a ros2_logs session written by agv_logging, plus small array helpers."""

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import pandas as pd
import yaml

WHEELS = ('fl', 'fr', 'rr', 'rl')


@dataclass
class Run:
    path: Path
    wheels: pd.DataFrame
    tf: pd.DataFrame
    loc: pd.DataFrame
    ctl: pd.DataFrame
    session: dict = field(default_factory=dict)
    params: dict = field(default_factory=dict)

    @property
    def name(self):
        return self.path.name

    @property
    def dt(self):
        """Nominal sample period [s]."""
        rate = self.session.get('rate_hz')
        if rate:
            return 1.0 / float(rate)
        return float(np.median(np.diff(self.wheels['t']))) if len(self.wheels) > 1 else 0.1

    @property
    def complete(self):
        return 'ended' in self.session

    def node_params(self, node):
        return (self.params.get(node) or {}).get('ros__parameters', {}) or {}


def _read_csv(path):
    try:
        return pd.read_csv(path)
    except (FileNotFoundError, pd.errors.EmptyDataError):
        return pd.DataFrame(columns=['tick', 't', 't_rel'])


def _read_yaml(path):
    try:
        with open(path, encoding='utf-8') as f:
            return yaml.safe_load(f) or {}
    except (FileNotFoundError, yaml.YAMLError):
        return {}


def load_run(path):
    """Load a session; the four CSVs are aligned row for row on `tick`."""
    path = Path(path).resolve()
    tables = [_read_csv(path / f) for f in
              ('wheels.csv', 'tf.csv', 'localization.csv', 'control.csv')]
    ticks = sorted(set().union(*(set(d['tick'].dropna().astype(int)) for d in tables)))
    aligned = []
    for d in tables:
        d = d.dropna(subset=['tick']).astype({'tick': int}).drop_duplicates('tick')
        d = d.set_index('tick').reindex(ticks)
        d.index.name = 'tick'
        aligned.append(d.reset_index())
    # t / t_rel of a row missing from one file come from the others
    t = pd.concat([d['t'] for d in aligned], axis=1).bfill(axis=1).iloc[:, 0]
    t_rel = pd.concat([d['t_rel'] for d in aligned], axis=1).bfill(axis=1).iloc[:, 0]
    for d in aligned:
        d['t'], d['t_rel'] = t.to_numpy(), t_rel.to_numpy()
    wheels, tf, loc, ctl = aligned
    return Run(path=path, wheels=wheels, tf=tf, loc=loc, ctl=ctl,
               session=_read_yaml(path / 'session.yaml'),
               params=_read_yaml(path / 'params.yaml'))


def find_log_root(start=None):
    """<workspace>/ros2_logs, the workspace being where this folder sits."""
    here = Path(start or __file__).resolve()
    for p in [here, *here.parents]:
        if (p / 'src').is_dir() and (p / 'ros2_logs').is_dir():
            return p / 'ros2_logs'
    return Path.cwd() / 'ros2_logs'


def resolve_sessions(names, all_sessions=False):
    root = find_log_root()
    if all_sessions:
        return sorted(p for p in root.iterdir()
                      if p.is_dir() and not p.is_symlink() and (p / 'wheels.csv').exists())
    out = []
    for n in names or ['latest']:
        p = Path(n)
        if not p.exists():
            p = root / n
        if not (p / 'wheels.csv').exists():
            raise SystemExit(f'not a session folder (no wheels.csv): {n}')
        out.append(p.resolve())
    return out


# --------------------------------------------------------------- array helpers

def col(df, name):
    """Column as float array, all-NaN if the column is missing."""
    if name in df:
        return pd.to_numeric(df[name], errors='coerce').to_numpy(dtype=float)
    return np.full(len(df), np.nan)


def runs_of(mask, min_len=1):
    """(start, stop) index pairs of the True runs in a boolean array."""
    m = np.concatenate([[False], np.asarray(mask, bool), [False]])
    edges = np.flatnonzero(np.diff(m.astype(int)))
    return [(a, b) for a, b in zip(edges[::2], edges[1::2]) if b - a >= min_len]


def dilate(mask, n):
    """Grow every True sample by n samples on both sides."""
    mask = np.asarray(mask, bool)
    if n <= 0 or not mask.any():
        return mask.copy()
    k = np.ones(2 * n + 1)
    return np.convolve(mask.astype(float), k, mode='same') > 0


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


def uniform(t, arrays, dt):
    """Resample arrays sampled at the (jittery) times t onto an even dt grid.

    The logger's timer jitters by tens of ms, which matters when fitting
    dynamics at 10 Hz. Gaps stay NaN: a grid point is NaN when the nearest
    original sample is.
    """
    t = np.asarray(t, float)
    ok_t = np.isfinite(t)
    t = t[ok_t]
    grid = np.arange(t[0], t[-1] + 1e-9, dt)
    nearest = np.clip(np.searchsorted(t, grid), 0, len(t) - 1)
    out = []
    for a in arrays:
        a = np.asarray(a, float)[ok_t]
        ok = np.isfinite(a)
        if ok.sum() < 2:
            out.append(np.full(grid.size, np.nan))
            continue
        r = np.interp(grid, t[ok], a[ok])
        r[~ok[nearest]] = np.nan
        out.append(r)
    return grid, out
