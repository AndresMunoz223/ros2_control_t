import math

import numpy as np
import pytest

from agv_logging.spread import (particle_spread, path_length, path_tracking_errors,
                                pose_covariance_stats, yaw_from_quaternion)


def test_uniform_weights_match_numpy():
    rng = np.random.default_rng(0)
    xs = rng.normal(1.0, 0.3, 2000)
    ys = rng.normal(-2.0, 0.1, 2000)
    yaws = rng.normal(0.5, 0.05, 2000)
    s = particle_spread(xs, ys, yaws, np.ones(2000))

    assert s['n'] == 2000
    assert s['neff'] == pytest.approx(2000)
    assert s['x'] == pytest.approx(xs.mean())
    assert s['std_x'] == pytest.approx(xs.std())
    assert s['std_y'] == pytest.approx(ys.std())
    assert s['yaw'] == pytest.approx(yaws.mean(), abs=1e-3)
    assert s['std_yaw'] == pytest.approx(yaws.std(), rel=0.02)
    assert s['sigma_major'] == pytest.approx(xs.std(), rel=0.02)
    assert s['sigma_minor'] == pytest.approx(ys.std(), rel=0.05)
    assert s['spread'] == pytest.approx(math.hypot(xs.std(), ys.std()))


def test_yaw_statistics_survive_the_pi_wrap():
    yaws = np.array([math.pi - 0.01, -math.pi + 0.01])
    s = particle_spread([0, 0], [0, 0], yaws, [1, 1])
    assert abs(abs(s['yaw']) - math.pi) < 1e-9
    assert s['std_yaw'] == pytest.approx(0.01, rel=1e-3)


def test_weights_are_normalised_and_bad_weights_fall_back_to_uniform():
    s = particle_spread([0.0, 10.0], [0.0, 0.0], [0.0, 0.0], [3.0, 1.0])
    assert s['x'] == pytest.approx(2.5)
    assert s['wmax'] == pytest.approx(0.75)
    assert s['neff'] == pytest.approx(1.0 / (0.75 ** 2 + 0.25 ** 2))

    s = particle_spread([0.0, 10.0], [0.0, 0.0], [0.0, 0.0], [0.0, 0.0])
    assert s['x'] == pytest.approx(5.0)


def test_ellipse_follows_a_diagonal_cloud():
    t = np.linspace(-1, 1, 101)
    s = particle_spread(t, t, np.zeros_like(t), np.ones_like(t))
    assert s['ellipse_angle'] == pytest.approx(math.pi / 4)
    assert s['sigma_minor'] == pytest.approx(0.0, abs=1e-9)


def test_empty_cloud():
    assert particle_spread([], [], [], []) == {'n': 0}


def test_pose_covariance_stats():
    cov = [0.0] * 36
    cov[0], cov[1], cov[7], cov[35] = 0.04, 0.01, 0.09, 0.0025
    s = pose_covariance_stats(cov)
    assert s == pytest.approx({'std_x': 0.2, 'std_y': 0.3, 'std_yaw': 0.05, 'cov_xy': 0.01})


def test_cross_track_error_is_signed_left_positive():
    px, py = [0.0, 1.0, 2.0], [0.0, 0.0, 0.0]   # path along +x
    xte, end = path_tracking_errors(px, py, 0.5, 0.2)
    assert xte == pytest.approx(0.2)
    assert end == pytest.approx(math.hypot(1.5, 0.2))
    xte, _ = path_tracking_errors(px, py, 1.5, -0.3)
    assert xte == pytest.approx(-0.3)


def test_cross_track_error_past_the_end_is_distance_to_the_end():
    xte, end = path_tracking_errors([0.0, 1.0], [0.0, 0.0], 2.0, 0.0)
    assert abs(xte) == pytest.approx(1.0)
    assert end == pytest.approx(1.0)


def test_degenerate_paths():
    assert all(math.isnan(v) for v in path_tracking_errors([], [], 0, 0))
    assert path_tracking_errors([1.0], [1.0], 1.0, 2.0) == pytest.approx((1.0, 1.0))
    # repeated points must not divide by zero
    xte, _ = path_tracking_errors([0.0, 0.0, 1.0], [0.0, 0.0, 0.0], 0.5, 0.1)
    assert xte == pytest.approx(0.1)
    assert path_length([0, 3], [0, 4]) == pytest.approx(5.0)


def test_yaw_from_quaternion():
    a = 2.5
    assert yaw_from_quaternion(0, 0, math.sin(a / 2), math.cos(a / 2)) == pytest.approx(a)
