import csv
import json
import math

import numpy as np
import pytest

from alphabot_utils.motion_analysis import analyse, find_manual_segments, load_session

RADIUS = 0.0533
SEPARATION = 0.222


def write_csv(path, header, rows):
    with open(path, "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(header)
        writer.writerows(rows)


def wheel_speed(t, t_move, target, gain=1.0, tau=0.1):
    return 0.0 if t < t_move else gain * target * (1.0 - math.exp(-(t - t_move) / tau))


@pytest.fixture
def rotate_session(tmp_path):
    """Rotate step at t=100: setpoint reaches Pico 150 ms later, left moves 50 ms after
    that, right 300 ms after that and only reaches 90 % of its target."""
    with open(tmp_path / "meta.json", "w") as handle:
        json.dump({"wheel_radius": RADIUS, "wheel_separation": SEPARATION}, handle)
    write_csv(tmp_path / "events.csv", ["t", "event"],
              [[100.0, "begin,rotate_ccw_1.00,0.0,1.0"], [103.0, "end,rotate_ccw_1.00"]])
    target_r = SEPARATION / 2.0 / RADIUS
    t_sp, t_move_l, t_move_r = 100.15, 100.20, 100.45
    rows = []
    for t in np.arange(99.0, 104.0, 0.02):
        active = t_sp <= t < 103.0
        sp_l, sp_r = (-target_r, target_r) if active else (0.0, 0.0)
        actual_l = -wheel_speed(t, t_move_l, target_r) if active else 0.0
        actual_r = wheel_speed(t, t_move_r, target_r, gain=0.9) if active else 0.0
        pwm_l = (-30 if t >= t_move_l else -10) if active else 0
        pwm_r = (80 if t >= t_move_r else 40) if active else 0
        received = math.ceil(t * 10.0) / 10.0 + 0.01  # 10 Hz batched delivery
        pico_ms = (t - 99.0) * 1000.0 + 5000.0
        rows.append([received, pico_ms, sp_l, sp_r, actual_l, actual_r, 0, 0, 0, 0,
                     pwm_l, pwm_r, 12.0, 0])
    write_csv(tmp_path / "pid.csv",
              ["t", "pico_ms", "target_l", "target_r", "actual_l", "actual_r", "ff_l", "ff_r",
               "pid_l", "pid_r", "pwm_l", "pwm_r", "battery_v", "skipped"], rows)
    return tmp_path


def test_rotate_step_timing_and_mismatch(rotate_session):
    _, results, _ = analyse(load_session(str(rotate_session)))
    assert len(results) == 1
    r = results[0]
    assert r["link_delay_l_s"] == pytest.approx(0.15, abs=0.03)
    assert r["dead_time_l_s"] == pytest.approx(0.05, abs=0.03)
    assert r["dead_time_r_s"] == pytest.approx(0.30, abs=0.03)
    assert r["breakaway_pwm_l"] == 30
    assert r["breakaway_pwm_r"] == 80
    assert r["lr_speed_ratio"] == pytest.approx(1.0 / 0.9, rel=0.02)
    assert r["ss_err_r_pct"] == pytest.approx(-10.0, abs=1.0)


def test_manual_segments_split_on_stop_and_silence():
    t = np.array([0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 5.0, 5.1, 5.2, 5.3, 5.4, 5.5, 5.6])
    wz = np.array([1, 1, 1, 1, 1, 1, 1, 0, 0, 1, 1, 1, 1, 1, 1, 1], dtype=float)
    session = {"cmd_vel": {"t": t, "vx": np.zeros_like(t), "wz": wz}}
    segments = find_manual_segments(session)
    assert [(s["t0"], s["t1"]) for s in segments] == [(0.0, 0.6), (5.0, 5.6)]
    assert all(s["w"] == 1.0 for s in segments)
