#!/usr/bin/env python3
"""Analyse a motion_recorder session: wheel delay, breakaway PWM, L/R mismatch, yaw.

Usage: motion_analysis.py <session_dir> [--no-plots] [--move-threshold 0.3]

Writes ``summary.csv`` and ``plots/*.png`` into the session directory and prints a
per-segment report. Segments come from ``/motion_test/event`` markers; without
markers, contiguous non-zero ``/cmd_vel`` periods are used.

Timing chain per wheel (needs the temporary firmware PID stream):
  t0 (command published) --link_delay--> Pico setpoint != 0
     --dead_time--> wheel speed >= move threshold --> 90 % of target (rise_time)
"""

import argparse
import csv
import json
import math
import os
import sys

import numpy as np

WHEELS = ("l", "r")
STEADY_FRACTION = 0.5


# ---------------------------------------------------------------- loading

def load_csv(path, text_columns=()):
    if not os.path.exists(path):
        return {}
    with open(path, newline="") as handle:
        reader = csv.reader(handle)
        try:
            header = next(reader)
        except StopIteration:
            return {}
        rows = [row for row in reader if len(row) == len(header)]
    data = {}
    for index, name in enumerate(header):
        values = [row[index] for row in rows]
        if name in text_columns:
            data[name] = values
        else:
            data[name] = np.array([float(v) if v != "" else math.nan for v in values])
    return data


def align_pid_time(t_received, pico_ms):
    """Map Pico millis onto ROS time; rows arrive in batches so use the minimum offset."""
    aligned = np.empty_like(t_received)
    if len(t_received) == 0:
        return aligned
    # Split where the Pico clock jumps backwards (reset).
    breaks = np.flatnonzero(np.diff(pico_ms) < 0) + 1
    for chunk in np.split(np.arange(len(t_received)), breaks):
        pico_s = pico_ms[chunk] / 1000.0
        aligned[chunk] = pico_s + np.min(t_received[chunk] - pico_s)
    return aligned


def load_session(session_dir):
    meta_path = os.path.join(session_dir, "meta.json")
    meta = {}
    if os.path.exists(meta_path):
        with open(meta_path) as handle:
            meta = json.load(handle)
    s = {"meta": meta, "dir": session_dir}
    for name in ("cmd_vel", "cmd_vel_mux", "cmd_vel_limited", "joint_states", "odom",
                 "imu", "battery", "pid"):
        s[name] = load_csv(os.path.join(session_dir, name + ".csv"))
    s["events"] = load_csv(os.path.join(session_dir, "events.csv"), text_columns=("event",))
    if s["pid"].get("t") is not None and len(s["pid"]["t"]):
        s["pid"]["t_pico"] = align_pid_time(s["pid"]["t"], s["pid"]["pico_ms"])
    return s


def has(stream):
    return bool(stream) and len(stream.get("t", [])) > 0


# ---------------------------------------------------------------- segments

def find_segments(session):
    events = session["events"]
    segments = []
    if has(events):
        open_segment = None
        for t, text in zip(events["t"], events["event"]):
            parts = text.split(",")
            if parts[0] == "begin" and len(parts) >= 4:
                open_segment = {"name": parts[1], "t0": t, "v": float(parts[2]),
                                "w": float(parts[3]), "ramp": parts[1].startswith("ramp")}
            elif open_segment and (parts[0] in ("end", "aborted", "sequence_done")):
                open_segment["t1"] = t
                if parts[0] == "aborted":
                    open_segment["name"] += "_aborted"
                segments.append(open_segment)
                open_segment = None
        if segments:
            return segments
    return find_manual_segments(session)


def find_manual_segments(session, gap=0.6, min_duration=0.5):
    cmd = session["cmd_vel"] if has(session["cmd_vel"]) else session["cmd_vel_mux"]
    if not has(cmd):
        return []
    moving = np.flatnonzero((np.abs(cmd["vx"]) > 1e-3) | (np.abs(cmd["wz"]) > 1e-3))
    if len(moving) == 0:
        return []
    # A zero command in between or a silence longer than `gap` ends a segment.
    split = (np.diff(moving) > 1) | (np.diff(cmd["t"][moving]) > gap)
    result = []
    for number, group in enumerate(np.split(moving, np.flatnonzero(split) + 1), 1):
        t0, t1 = cmd["t"][group[0]], cmd["t"][group[-1]]
        if t1 - t0 < min_duration:
            continue
        result.append({"name": f"manual_{number}", "t0": t0, "t1": t1,
                       "v": float(np.median(cmd["vx"][group])),
                       "w": float(np.median(cmd["wz"][group])), "ramp": False})
    return result


# ---------------------------------------------------------------- metrics

def wheel_targets(v, w, radius, separation):
    return {"l": (v - w * separation / 2.0) / radius, "r": (v + w * separation / 2.0) / radius}


def first_time(t, x, threshold, start, sign, end=math.inf):
    """First t in [start, end] where sign * x >= threshold."""
    mask = (t >= start) & (t <= end) & (sign * x >= threshold)
    index = np.flatnonzero(mask)
    return float(t[index[0]]) if len(index) else None


def window(stream, column, a, b):
    if not has(stream) or column not in stream:
        return np.array([])
    t = stream.get("t_pico", stream["t"])
    mask = (t >= a) & (t <= b)
    return stream[column][mask]


def mean_or_nan(values):
    values = values[np.isfinite(values)] if len(values) else values
    return float(np.mean(values)) if len(values) else math.nan


def value_at(stream, column, t_value):
    t = stream.get("t_pico", stream["t"])
    index = np.searchsorted(t, t_value)
    index = min(max(index, 0), len(t) - 1)
    return float(stream[column][index])


def imu_bias(session, segments, settle=1.0):
    imu = session["imu"]
    if not has(imu):
        return 0.0
    still = np.ones(len(imu["t"]), dtype=bool)
    for seg in segments:
        still &= ~((imu["t"] >= seg["t0"]) & (imu["t"] <= seg["t1"] + settle))
    return float(np.median(imu["gz"][still])) if np.count_nonzero(still) >= 10 else 0.0


def analyse_segment(session, seg, move_threshold, gz_bias):
    meta = session["meta"]
    radius = meta.get("wheel_radius", 0.0533)
    separation = meta.get("wheel_separation", 0.222)
    t0, t1 = seg["t0"], seg["t1"]
    duration = t1 - t0
    ss_start = t0 + (1.0 - STEADY_FRACTION) * duration
    targets = wheel_targets(seg["v"], seg["w"], radius, separation)
    pid = session["pid"]
    js = session["joint_states"]
    result = {"segment": seg["name"], "v_cmd": seg["v"], "w_cmd": seg["w"],
              "duration_s": duration, "ramp": int(seg["ramp"])}

    limited = session["cmd_vel_limited"]
    if has(limited) and not seg["ramp"]:
        if abs(seg["w"]) > 1e-6:
            sign = math.copysign(1.0, seg["w"])
            reached = first_time(limited["t"], limited["wz"], 0.9 * abs(seg["w"]), t0, sign, t1)
        else:
            sign = math.copysign(1.0, seg["v"])
            reached = first_time(limited["t"], limited["vx"], 0.9 * abs(seg["v"]), t0, sign, t1)
        result["sw_ramp_s"] = reached - t0 if reached is not None else math.nan

    for side in WHEELS:
        target = targets[side]
        result[f"target_{side}"] = target
        sign = math.copysign(1.0, target) if abs(target) > 1e-6 else 0.0

        if has(pid):
            t_pid = pid["t_pico"]
            if sign != 0.0:
                t_sp = first_time(t_pid, pid[f"target_{side}"], 1e-6, t0, sign, t1)
                if t_sp is not None:
                    result[f"link_delay_{side}_s"] = t_sp - t0
                    t_move = first_time(t_pid, pid[f"actual_{side}"], move_threshold, t_sp, sign, t1)
                    if t_move is not None:
                        result[f"dead_time_{side}_s"] = t_move - t_sp
                        result[f"breakaway_pwm_{side}"] = abs(value_at(pid, f"pwm_{side}", t_move))
                        result[f"breakaway_setpoint_{side}"] = abs(
                            value_at(pid, f"target_{side}", t_move))
                    if not seg["ramp"]:
                        final_sp = abs(mean_or_nan(window(pid, f"target_{side}", ss_start, t1)))
                        t90 = first_time(t_pid, pid[f"actual_{side}"], 0.9 * final_sp, t_sp, sign, t1)
                        result[f"rise_{side}_s"] = t90 - t_sp if t90 is not None else math.nan
                        peak = window(pid, f"actual_{side}", t_sp, t1)
                        if len(peak) and final_sp > 0:
                            result[f"overshoot_{side}_pct"] = (
                                (np.max(sign * peak) / final_sp) - 1.0) * 100.0
            if not seg["ramp"]:
                actual = window(pid, f"actual_{side}", ss_start, t1)
                setpoint = window(pid, f"target_{side}", ss_start, t1)
                pwm = window(pid, f"pwm_{side}", ss_start, t1)
                result[f"ss_setpoint_{side}"] = mean_or_nan(setpoint)
                result[f"ss_actual_{side}"] = mean_or_nan(actual)
                result[f"ss_actual_std_{side}"] = float(np.std(actual)) if len(actual) else math.nan
                result[f"ss_pwm_{side}"] = mean_or_nan(pwm)
                sp = result[f"ss_setpoint_{side}"]
                if abs(sp) > 1e-6:
                    result[f"ss_err_{side}_pct"] = (result[f"ss_actual_{side}"] - sp) / abs(sp) * 100

        if has(js):
            if sign != 0.0:
                t_js = first_time(js["t"], js[f"vel_{side}"], move_threshold, t0, sign, t1)
                result[f"js_move_{side}_s"] = t_js - t0 if t_js is not None else math.nan
            if not seg["ramp"]:
                result[f"js_ss_vel_{side}"] = mean_or_nan(window(js, f"vel_{side}", ss_start, t1))
            positions = js[f"pos_{side}"]
            if len(positions) > 1:
                result[f"travel_{side}_rad"] = float(
                    np.interp(t1, js["t"], positions) - np.interp(t0, js["t"], positions))

    if not seg["ramp"]:
        source = "ss_actual" if has(pid) else "js_ss_vel"
        left, right = result.get(f"{source}_l", math.nan), result.get(f"{source}_r", math.nan)
        if abs(right) > 1e-6:
            result["lr_speed_ratio"] = abs(left) / abs(right)
    travel_l, travel_r = result.get("travel_l_rad"), result.get("travel_r_rad")
    if travel_l is not None and travel_r is not None and abs(travel_r) > 1e-6:
        result["lr_travel_ratio"] = abs(travel_l) / abs(travel_r)

    imu = session["imu"]
    if has(imu):
        gz = imu["gz"] - gz_bias
        if not seg["ramp"]:
            result["ss_imu_wz"] = mean_or_nan(window({"t": imu["t"], "gz": gz}, "gz", ss_start, t1))
        mask = (imu["t"] >= t0) & (imu["t"] <= t1 + 1.0)
        if np.count_nonzero(mask) > 1:
            integrate = getattr(np, "trapezoid", None) or np.trapz
            result["yaw_imu_deg"] = math.degrees(float(integrate(gz[mask], imu["t"][mask])))
    odom = session["odom"]
    if has(odom):
        if not seg["ramp"]:
            result["ss_odom_wz"] = mean_or_nan(window(odom, "wz", ss_start, t1))
            result["ss_odom_vx"] = mean_or_nan(window(odom, "vx", ss_start, t1))
        mask = (odom["t"] >= t0) & (odom["t"] <= t1 + 1.0)
        if np.count_nonzero(mask) > 1:
            yaw = np.unwrap(odom["yaw"][mask])
            result["yaw_odom_deg"] = math.degrees(float(yaw[-1] - yaw[0]))
    if "yaw_imu_deg" in result and "yaw_odom_deg" in result and abs(result["yaw_odom_deg"]) > 5:
        result["yaw_imu_over_odom"] = result["yaw_imu_deg"] / result["yaw_odom_deg"]
    battery = window(session["battery"], "voltage", t0, t1)
    if len(battery):
        result["battery_v"] = mean_or_nan(battery)
    return result


def analyse(session, move_threshold=0.3):
    segments = find_segments(session)
    bias = imu_bias(session, segments)
    return segments, [analyse_segment(session, seg, move_threshold, bias) for seg in segments], bias


# ---------------------------------------------------------------- reporting

def fmt(value, scale=1.0, digits=2):
    if value is None or (isinstance(value, float) and not math.isfinite(value)):
        return "-"
    return f"{value * scale:.{digits}f}"


def print_report(results, has_pid, bias):
    print(f"IMU gyro-z bias removed: {bias:+.4f} rad/s")
    if not has_pid:
        print("NOTE: no firmware PID rows -> delays use 10 Hz joint_states (coarse), no PWM data.")
    header = (f"{'segment':<22}{'tgt L/R rad/s':>15}{'link ms L/R':>13}{'dead ms L/R':>13}"
              f"{'rise ms L/R':>13}{'brkPWM L/R':>12}{'ss err% L/R':>13}{'L/R':>6}"
              f"{'yaw imu/odom':>14}")
    print(header)
    print("-" * len(header))
    for r in results:
        pair = lambda key, scale=1.0, digits=0: (  # noqa: E731
            f"{fmt(r.get(key.format('l')), scale, digits)}/{fmt(r.get(key.format('r')), scale, digits)}")
        dead_key = "dead_time_{}_s" if has_pid else "js_move_{}_s"
        print(f"{r['segment'][:21]:<22}"
              f"{fmt(r['target_l'], 1, 1) + '/' + fmt(r['target_r'], 1, 1):>15}"
              f"{pair('link_delay_{}_s', 1000):>13}{pair(dead_key, 1000):>13}"
              f"{pair('rise_{}_s', 1000):>13}{pair('breakaway_pwm_{}'):>12}"
              f"{pair('ss_err_{}_pct', 1, 1):>13}{fmt(r.get('lr_speed_ratio'), 1, 2):>6}"
              f"{fmt(r.get('yaw_imu_deg'), 1, 0) + '/' + fmt(r.get('yaw_odom_deg'), 1, 0):>14}")
    print()
    for line in overall_findings(results, has_pid):
        print("* " + line)


def mean_metric(results, key, select=lambda r: True):
    values = [r[key] for r in results if key in r and select(r) and math.isfinite(r[key])]
    return (float(np.mean(values)), len(values)) if values else (math.nan, 0)


def overall_findings(results, has_pid):
    lines = []
    dead = "dead_time_{}_s" if has_pid else "js_move_{}_s"
    for label, select in (("rotate", lambda r: abs(r["w_cmd"]) > 1e-6 and abs(r["v_cmd"]) < 1e-6),
                          ("straight", lambda r: abs(r["v_cmd"]) > 1e-6 and abs(r["w_cmd"]) < 1e-6)):
        (dl, nl), (dr, nr) = (mean_metric(results, dead.format(s), select) for s in WHEELS)
        if nl and nr:
            what = "dead time (setpoint -> moving)" if has_pid else "command -> moving (10 Hz)"
            lines.append(f"{label}: mean {what} L={dl * 1000:.0f} ms, R={dr * 1000:.0f} ms")
        ramp, n = mean_metric(results, "sw_ramp_s", select)
        if n:
            lines.append(f"{label}: controller accel-limit ramp to 90% command = {ramp * 1000:.0f} ms "
                         "(software, not hardware)")
        ratio, n = mean_metric(results, "lr_speed_ratio", select)
        if n:
            lines.append(f"{label}: steady |L|/|R| speed ratio = {ratio:.3f} (1.000 = matched)")
        err = [mean_metric(results, f"ss_err_{s}_pct", select)[0] for s in WHEELS]
        if all(math.isfinite(e) for e in err):
            lines.append(f"{label}: steady tracking error L={err[0]:+.1f}% R={err[1]:+.1f}%")
    if has_pid:
        pwm = [mean_metric(results, f"breakaway_pwm_{s}")[0] for s in WHEELS]
        if all(math.isfinite(p) for p in pwm):
            lines.append(f"mean breakaway PWM L={pwm[0]:.0f} R={pwm[1]:.0f} (of 255)")
    drift, n = mean_metric(results, "ss_imu_wz",
                           lambda r: abs(r["v_cmd"]) > 1e-6 and abs(r["w_cmd"]) < 1e-6)
    if n:
        lines.append(f"straight: IMU yaw drift {math.degrees(drift):+.2f} deg/s "
                     "(+ = turning left/CCW)")
    ratio, n = mean_metric(results, "yaw_imu_over_odom")
    if n:
        lines.append(f"IMU yaw / odom yaw = {ratio:.3f} (<1: wheels slip or wheel_separation too small)")
    return lines


def write_summary(results, path):
    keys = []
    for r in results:
        keys += [k for k in r if k not in keys]
    with open(path, "w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=keys)
        writer.writeheader()
        for r in results:
            writer.writerow({k: (f"{v:.6g}" if isinstance(v, float) else v) for k, v in r.items()})


def plot_segments(session, segments, bias, out_dir):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    os.makedirs(out_dir, exist_ok=True)
    meta = session["meta"]
    pid, js = session["pid"], session["joint_states"]
    colors = {"l": "tab:blue", "r": "tab:red"}
    for number, seg in enumerate(segments, 1):
        a, b = seg["t0"] - 0.5, seg["t1"] + 1.0
        rel = lambda t: t - seg["t0"]  # noqa: E731
        fig, axes = plt.subplots(4, 1, figsize=(11, 11), sharex=True)
        targets = wheel_targets(seg["v"], seg["w"], meta.get("wheel_radius", 0.0533),
                                meta.get("wheel_separation", 0.222))
        ax = axes[0]
        for side in WHEELS:
            c = colors[side]
            ax.axhline(targets[side], color=c, ls=":", lw=1, label=f"cmd target {side.upper()}")
            if has(pid):
                m = (pid["t_pico"] >= a) & (pid["t_pico"] <= b)
                ax.step(rel(pid["t_pico"][m]), pid[f"target_{side}"][m], where="post", color=c,
                        ls="--", lw=1, label=f"Pico setpoint {side.upper()}")
                ax.plot(rel(pid["t_pico"][m]), pid[f"actual_{side}"][m], color=c, lw=1.5,
                        label=f"Pico actual {side.upper()}")
            if has(js):
                m = (js["t"] >= a) & (js["t"] <= b)
                ax.plot(rel(js["t"][m]), js[f"vel_{side}"][m], "o", color=c, ms=3, alpha=0.6,
                        label=f"joint_states {side.upper()}")
        ax.set_ylabel("wheel rad/s")
        ax.legend(fontsize=7, ncol=4)
        ax.set_title(f"{seg['name']}  v={seg['v']:.2f} m/s  w={seg['w']:.2f} rad/s")

        ax = axes[1]
        if has(pid):
            m = (pid["t_pico"] >= a) & (pid["t_pico"] <= b)
            for side in WHEELS:
                ax.step(rel(pid["t_pico"][m]), pid[f"pwm_{side}"][m], where="post",
                        color=colors[side], label=f"PWM {side.upper()}")
            ax.legend(fontsize=7)
        else:
            ax.text(0.5, 0.5, "no firmware PID data", transform=ax.transAxes, ha="center")
        ax.set_ylabel("applied PWM")

        for ax, column, odom_col, label in ((axes[2], "wz", "wz", "yaw rate rad/s"),
                                            (axes[3], "vx", "vx", "linear m/s")):
            for name, style in (("cmd_vel", "k:"), ("cmd_vel_limited", "k-")):
                stream = session[name]
                if has(stream):
                    m = (stream["t"] >= a) & (stream["t"] <= b)
                    ax.step(rel(stream["t"][m]), stream[column][m], style, where="post", lw=1,
                            label=name)
            if has(session["odom"]):
                o = session["odom"]
                m = (o["t"] >= a) & (o["t"] <= b)
                ax.plot(rel(o["t"][m]), o[odom_col][m], color="tab:green", label="odom")
            if column == "wz" and has(session["imu"]):
                i = session["imu"]
                m = (i["t"] >= a) & (i["t"] <= b)
                ax.plot(rel(i["t"][m]), i["gz"][m] - bias, color="tab:purple", lw=1,
                        label="IMU gz")
            ax.set_ylabel(label)
            ax.legend(fontsize=7, ncol=4)
        axes[-1].set_xlabel("time since command [s]")
        for ax in axes:
            ax.grid(alpha=0.3)
            ax.axvline(0.0, color="gray", lw=0.8)
            ax.axvline(seg["t1"] - seg["t0"], color="gray", lw=0.8)
        fig.tight_layout()
        fig.savefig(os.path.join(out_dir, f"{number:02d}_{seg['name']}.png"), dpi=90)
        plt.close(fig)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("session_dir")
    parser.add_argument("--move-threshold", type=float, default=0.3,
                        help="wheel speed [rad/s] that counts as 'moving' (default 0.3)")
    parser.add_argument("--no-plots", action="store_true")
    args = parser.parse_args(argv)

    session = load_session(args.session_dir)
    segments, results, bias = analyse(session, args.move_threshold)
    if not results:
        print("No motion segments found (no events and no non-zero /cmd_vel).")
        return 1
    print_report(results, has(session["pid"]), bias)
    summary = os.path.join(args.session_dir, "summary.csv")
    write_summary(results, summary)
    print(f"\nSummary: {summary}")
    if not args.no_plots:
        plot_dir = os.path.join(args.session_dir, "plots")
        plot_segments(session, segments, bias, plot_dir)
        print(f"Plots:   {plot_dir}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
