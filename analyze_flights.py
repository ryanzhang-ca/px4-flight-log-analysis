#!/usr/bin/env python3
"""
analyze_flights.py - flight-log health check for a PX4 multicopter.

Usage:
    python analyze_flights.py logs/*.ulg

For every .ulg log this script:
  1. finds when the drone was actually in the air (takeoff -> landing),
  2. computes summary stats (flight time, modes, max altitude, distance, warnings),
  3. checks attitude tracking, vibration, battery, motor balance,
     hover throttle / thrust margin and estimator (EKF) / GPS health,
  4. saves labelled plots to plots/ and a results table to results/.

Ground rule: every number printed comes straight from the log, or from a
formula applied to logged data that is written out in the code. If a topic is
missing, the script says so instead of guessing.

Dependencies: pyulog, numpy, matplotlib  (pip install -r requirements.txt)
"""

import json
import os
import re
import sys
from glob import glob
from multiprocessing import Pool, cpu_count

import numpy as np
import matplotlib

matplotlib.use("Agg")  # draw straight to PNG files, no window needed
import matplotlib.pyplot as plt
from pyulog import ULog

# ---------------------------------------------------------------------------
# Settings. These are choices I made for this analysis, not PX4 values,
# unless the comment says otherwise.
# ---------------------------------------------------------------------------
PLOT_DIR = "plots"
RESULTS_DIR = "results"

G = 9.80665  # gravity, m/s^2

# A log only counts as a real flight if it was airborne at least this long and
# climbed at least this high. Anything less is treated as a ground test / hop.
MIN_AIRBORNE_S = 10.0
MIN_ALTITUDE_M = 1.0

# PX4's land detector can say "airborne" as soon as the pilot raises throttle,
# while the drone is still sitting on the ground. So lift-off is taken as the
# first moment the altitude is this far above where the drone was sitting.
LIFTOFF_M = 0.3

# With the props off, the motors can run at 90 % command and draw almost nothing,
# while the height estimate drifts far enough to look like a lift-off. A real
# hover on this drone draws 14 A or more, so a "flight" that averages less than
# this was a bench test.
MIN_FLIGHT_CURRENT_A = 10.0

# In a normal flight the drone stays within about 10 degrees of the attitude the
# controller asks for. Past this many degrees it is tumbling, not flying.
LOST_CONTROL_DEG = 30.0

# Ignore this many seconds right after takeoff and right before landing when
# measuring "steady" flight, because takeoff and touchdown are messy transients.
SETTLE_S = 2.0

# "Hovering" = airborne, past the settle time, and roughly holding still:
HOVER_MAX_VZ = 0.3     # vertical speed below 0.3 m/s
HOVER_MAX_VXY = 1.0    # horizontal speed below 1 m/s (only if GPS velocity is valid)
HOVER_MAX_TILT = 10.0  # tilt below 10 degrees
HOVER_MAX_YAWRATE = 15.0  # yaw rate below 15 deg/s (yawing needs uneven CW/CCW motors)

# "Full throttle" = average of the 4 motor commands at or above this, for >= 0.3 s
FULL_THROTTLE_CMD = 0.90

# Flag a motor if its average hover output differs from the 4-motor mean by
# more than this fraction (my threshold, a judgement call, not a PX4 limit).
MOTOR_IMBALANCE_FLAG = 0.05

# PX4 Flight Review draws coloured bands on the "Vibration Metrics" plot of
# vehicle_imu_status.accel_vibration_metric at these values (m/s^2), see
# github.com/PX4/flight_review app/plot_app/configured_plots.py:
#   green below 4.905, orange 4.905 - 9.81, red above 9.81  (= 0.5 g and 1 g)
VIB_GREEN_MAX = 4.905
VIB_ORANGE_MAX = 9.81

# "What-if" hover thrust levels used only for the payload illustration.
HOVER_WHATIF = [0.70, 0.80]

# PX4 vehicle_status.nav_state numbers -> human-readable flight mode names
NAV_STATE_NAMES = {
    0: "Manual", 1: "Altitude", 2: "Position", 3: "Mission", 4: "Hold",
    5: "Return (RTL)", 6: "Position Slow", 10: "Acro", 12: "Descend",
    13: "Termination", 14: "Offboard", 15: "Stabilized", 17: "Takeoff",
    18: "Land", 19: "Follow Target", 20: "Precision Land", 21: "Orbit",
}


# ---------------------------------------------------------------------------
# Small helpers for reading the log
# ---------------------------------------------------------------------------
def topic(ulog, name, instance=0):
    """Return the data dict for a uORB topic (field name -> numpy array),
    or None if that topic was not logged."""
    for d in ulog.data_list:
        if d.name == name and d.multi_id == instance:
            return d.data
    return None


def seconds(ulog, timestamps):
    """Convert PX4 microsecond timestamps to seconds since the log started.
    (Cast to int64 first: a few timestamps are slightly *before* the log start,
    and unsigned subtraction would wrap around to a huge number.)"""
    return (timestamps.astype(np.int64) - np.int64(ulog.start_timestamp)) / 1e6


def hold(t_src, v_src, t_query):
    """Sample-and-hold lookup: for each time in t_query, return the most recent
    value of v_src. Used to line up topics that are logged at different rates."""
    idx = np.searchsorted(t_src, t_query, side="right") - 1
    return v_src[np.clip(idx, 0, len(v_src) - 1)]


def quat_to_euler_deg(w, x, y, z):
    """Quaternion (PX4 order w, x, y, z) -> roll, pitch, yaw in degrees."""
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return np.degrees(roll), np.degrees(pitch), np.degrees(yaw)


def thrust_direction(w, x, y, z):
    """Quaternion -> unit vector along the drone's own z axis, seen from the
    ground. The props push along this axis, so it is where the thrust points."""
    return np.vstack([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])


def wrap180(angle_deg):
    """Wrap an angle difference into -180..180 deg (so 359 vs 1 deg = 2 deg error)."""
    return (angle_deg + 180.0) % 360.0 - 180.0


def rms(x):
    x = x[np.isfinite(x)]
    return float(np.sqrt(np.mean(x ** 2))) if len(x) else None


def r(x, nd=2):
    """Round for printing; keep None as None."""
    return None if x is None else round(float(x), nd)


def contiguous_segments(t, mask, min_len_s=0.0):
    """Turn a boolean mask over time t into a list of (start, end) times."""
    segs, start = [], None
    for i, m in enumerate(mask):
        if m and start is None:
            start = t[i]
        if (not m or i == len(mask) - 1) and start is not None:
            end = t[i] if m else t[i - 1]
            if end - start >= min_len_s:
                segs.append((start, end))
            start = None
    return segs


def savefig(fig, name):
    os.makedirs(PLOT_DIR, exist_ok=True)
    path = os.path.join(PLOT_DIR, name)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path


def shade_air(ax, flight):
    """Grey background wherever the drone was airborne, on any time plot."""
    for a, b in flight["air_segments"]:
        ax.axvspan(a, b, color="0.92", zorder=0)


# ---------------------------------------------------------------------------
# 0. When was the drone flying?
# ---------------------------------------------------------------------------
def kill_intervals(ulog):
    """(start, end) of every time the kill switch was on
    (actuator_armed.manual_lockdown). A log can hold more than one: on the
    bench I sometimes flip it on, off, and on again."""
    aa = topic(ulog, "actuator_armed")
    if aa is None:
        return []
    killed = (aa["manual_lockdown"] > 0) | (aa["lockdown"] > 0)
    return [(float(a), float(b)) for a, b in contiguous_segments(seconds(ulog, aa["timestamp"]), killed)]


def cut_out_kills(a, b, kills):
    """Remove the killed stretches from the interval (a, b), because nothing can
    fly while the motors are cut. Returns the pieces that are left, each as
    (start, end, True if the kill switch is what ended it)."""
    pieces = []
    for k0, k1 in kills:
        if k1 <= a or k0 >= b:
            continue  # this kill is outside the interval
        if k0 > a:
            pieces.append((a, k0, True))
        a = k1  # carry on from where the switch was released
    if a < b:
        pieces.append((a, b, False))
    return pieces


def pointing_error(ulog):
    """Angle in degrees between where the controller wants the thrust to point
    and where it really points. Yaw is left out on purpose: turning on the spot
    doesn't make a drone fall. Returns (times, angles)."""
    att = topic(ulog, "vehicle_attitude")
    sp = topic(ulog, "vehicle_attitude_setpoint")
    t = seconds(ulog, att["timestamp"])
    t_sp = seconds(ulog, sp["timestamp"])
    actual = thrust_direction(*(att[f"q[{i}]"] for i in range(4)))
    wanted = thrust_direction(*(hold(t_sp, sp[f"q_d[{i}]"], t) for i in range(4)))
    # the dot product of two unit vectors is the cosine of the angle between them
    cos_angle = np.clip((actual * wanted).sum(axis=0), -1, 1)
    return t, np.degrees(np.arccos(cos_angle))


def flight_phases(ulog):
    """Use PX4's land detector (vehicle_land_detected.landed) to find the
    airborne intervals, then move each start to the real lift-off (altitude
    LIFTOFF_M above the ground level). If the kill switch was hit, the flight
    ends there, because the motors stop at that moment even if the land
    detector is late. If the drone lost control, the flight ends there too:
    during a tumble, numbers like "max altitude" stop meaning anything."""
    ld = topic(ulog, "vehicle_land_detected")
    t_ld = seconds(ulog, ld["timestamp"])
    landed = ld["landed"].astype(bool)
    kills = kill_intervals(ulog)

    # Airborne segments = stretches where landed == False
    segs = []
    for a, b in contiguous_segments(t_ld, ~landed):
        # the segment really ends at the next 'landed' sample
        nxt = t_ld[t_ld > b]
        end = float(nxt[0]) if len(nxt) else float(t_ld[-1])
        segs += cut_out_kills(float(a), end, kills)

    # Refine each start: first time the altitude rises LIFTOFF_M above the
    # height at which the land detector flipped (the drone was still on the
    # ground then). A segment that never climbs that far is a false detection,
    # and so is one where the battery current says the motors carried no load.
    lp = topic(ulog, "vehicle_local_position")
    t_lp = seconds(ulog, lp["timestamp"])
    bat = topic(ulog, "battery_status")
    t_bat = seconds(ulog, bat["timestamp"])
    t_err, err = pointing_error(ulog)
    refined, false_takeoffs, ld_starts = [], [], []
    kill_t = None  # the kill that ended the last flight, if one did
    lost_t = None  # when the last flight lost control, if it did
    for a, b, killed in segs:
        z_ground = float(hold(t_lp, lp["z"], np.array([a]))[0])
        w = (t_lp >= a) & (t_lp <= b)
        up = np.where(z_ground - lp["z"][w] > LIFTOFF_M)[0]
        if len(up) == 0:
            false_takeoffs.append((round(a, 1), round(b, 1)))
            continue
        liftoff = float(t_lp[w][up[0]])
        in_seg = (t_bat >= liftoff) & (t_bat <= b)
        if not in_seg.any() or bat["current_a"][in_seg].mean() < MIN_FLIGHT_CURRENT_A:
            false_takeoffs.append((round(a, 1), round(b, 1)))
            continue
        tumbling = (t_err >= liftoff) & (t_err <= b) & (err > LOST_CONTROL_DEG)
        lost_t = float(t_err[tumbling][0]) if tumbling.any() else None
        if lost_t is not None:
            b, killed = lost_t, False
        refined.append((liftoff, b))
        ld_starts.append(a)
        kill_t = b if killed else None

    return {"air_segments": refined, "kill_t": kill_t, "lost_t": lost_t, "false_takeoffs": false_takeoffs,
            "land_detector_takeoffs": ld_starts, "landed_at_end": bool(landed[-1])}


def in_air(flight, t, settle=0.0):
    """Boolean mask: True where time t is inside an airborne segment
    (optionally trimmed by `settle` seconds at both ends)."""
    m = np.zeros(len(t), dtype=bool)
    for a, b in flight["air_segments"]:
        m |= (t >= a + settle) & (t <= b - settle)
    return m


# ---------------------------------------------------------------------------
# 1. Summary: flight time, modes, altitude, distance, messages
# ---------------------------------------------------------------------------
def summary(ulog, flight, name):
    out = {}
    segs = flight["air_segments"]
    out["airborne_s"] = r(sum(b - a for a, b in segs), 1)
    out["takeoff_to_landing_s"] = r(segs[-1][1] - segs[0][0], 1) if segs else 0.0
    out["n_takeoffs"] = len(segs)
    out["false_takeoff_detections"] = flight["false_takeoffs"]
    out["land_detector_lead_s"] = r(segs[0][0] - flight["land_detector_takeoffs"][0], 1) if segs else None

    # --- flight modes, with time spent in each while armed ---
    vs = topic(ulog, "vehicle_status")
    t_vs = seconds(ulog, vs["timestamp"])
    armed = vs["arming_state"] == 2  # 2 = ARMED
    modes = {}
    for i in range(len(t_vs) - 1):
        if armed[i]:
            nm = NAV_STATE_NAMES.get(int(vs["nav_state"][i]), f"nav_state {vs['nav_state'][i]}")
            modes[nm] = modes.get(nm, 0.0) + (t_vs[i + 1] - t_vs[i])
    out["modes"] = {k: r(v, 1) for k, v in modes.items()}
    # mode timeline (for the overview plot)
    out["_mode_changes"] = [(float(t_vs[i]), NAV_STATE_NAMES.get(int(vs["nav_state"][i]), str(vs["nav_state"][i])))
                            for i in range(len(t_vs)) if i == 0 or vs["nav_state"][i] != vs["nav_state"][i - 1]]

    # --- altitude above the takeoff point ---
    lp = topic(ulog, "vehicle_local_position")
    t_lp = seconds(ulog, lp["timestamp"])
    z = lp["z"]  # NED frame: z is DOWN, so altitude = -z
    # ground level = height where the drone sat when the land detector first flipped
    t_ground = flight["land_detector_takeoffs"][0] if segs else t_lp[0]
    z_ref = float(hold(t_lp, z, np.array([t_ground]))[0])
    alt = z_ref - z
    air = in_air(flight, t_lp)
    out["max_alt_m"] = r(alt[air].max(), 1) if air.any() else None
    out["_alt"] = (t_lp, alt)

    # --- distance flown (horizontal), only if the EKF had a valid horizontal estimate ---
    xy_ok = (lp["xy_valid"] > 0) & (lp["v_xy_valid"] > 0)
    if (air & xy_ok).sum() > 10:
        # integrate horizontal ground speed over time: distance = sum(speed * dt)
        speed = np.hypot(lp["vx"], lp["vy"])
        dt = np.diff(t_lp, prepend=t_lp[0])
        out["horiz_path_m"] = r(np.sum((speed * dt)[air & xy_ok]), 1)
        x0 = hold(t_lp, lp["x"], np.array([segs[0][0]]))[0]
        y0 = hold(t_lp, lp["y"], np.array([segs[0][0]]))[0]
        out["max_horiz_from_takeoff_m"] = r(np.hypot(lp["x"] - x0, lp["y"] - y0)[air & xy_ok].max(), 1)
        out["vert_path_m"] = r(np.sum((np.abs(lp["vz"]) * dt)[air]), 1)
    else:
        out["horiz_path_m"] = None
        out["max_horiz_from_takeoff_m"] = None
        out["vert_path_m"] = r(np.sum((np.abs(lp["vz"]) * np.diff(t_lp, prepend=t_lp[0]))[air]), 1)
        out["distance_note"] = "no valid horizontal position (no GPS), so horizontal distance is not reported"

    # --- how the flight ended ---
    if flight["lost_t"] is not None:
        lt = flight["lost_t"]
        h_lost = float(z_ref - hold(t_lp, z, np.array([lt]))[0])
        if h_lost < LIFTOFF_M:
            out["ended_by"] = f"tipped over while landing at t={lt:.1f}s"
        else:
            # it was already falling at that moment, so give the height just before
            before = (t_lp >= lt - 1.0) & (t_lp <= lt)
            out["ended_by"] = f"lost control at t={lt:.1f}s, from {alt[before].max():.1f} m up"
    elif flight["kill_t"] is not None:
        kt = flight["kill_t"]
        z_kill = float(hold(t_lp, z, np.array([kt]))[0])
        vz_kill = float(hold(t_lp, lp["vz"], np.array([kt]))[0])
        h_kill = float(z[-1] - z_kill)  # height above where it came to rest
        out["ended_by"] = (f"kill switch at t={kt:.1f}s, {h_kill:.1f} m above the final resting point, "
                           f"descending at {vz_kill:.1f} m/s")
        out["kill_height_m"] = r(h_kill, 1)
    elif segs and not flight["landed_at_end"]:
        out["ended_by"] = "the log ends while it is still in the air"
    else:
        out["ended_by"] = "landing detected, then disarmed"

    # --- warnings / errors from the text log messages ---
    msgs = {}
    for m in ulog.logged_messages:
        lvl = m.log_level_str()
        if lvl in ("WARNING", "ERROR", "CRITICAL", "ALERT", "EMERGENCY"):
            txt = m.message.strip()
            t = (m.timestamp - ulog.start_timestamp) / 1e6
            if txt not in msgs:
                msgs[txt] = {"level": lvl, "first_t": round(t, 1), "count": 0}
            msgs[txt]["count"] += 1
    out["messages"] = msgs
    # informational messages that matter for the story (takeoff, RTL, takeover)
    out["info_events"] = [(round((m.timestamp - ulog.start_timestamp) / 1e6, 1), m.message.strip())
                          for m in ulog.logged_messages
                          if m.log_level_str() == "INFO" and any(k in m.message for k in
                          ("Takeoff", "Landing", "RTL", "took over", "Disarmed", "Armed"))]

    # Ground-test check (on the exact height, not the rounded one: log 46 reached 0.99 m)
    max_alt = alt[air].max() if air.any() else 0.0
    out["is_flight"] = bool(out["airborne_s"] >= MIN_AIRBORNE_S and max_alt >= MIN_ALTITUDE_M)
    return out


def plot_overview(name, flight, s):
    """Altitude vs time, with a coloured strip underneath showing the flight mode."""
    t, alt = s["_alt"]
    fig, (ax, axm) = plt.subplots(2, 1, figsize=(11, 4.8), sharex=True, gridspec_kw={"height_ratios": [4, 1]})
    shade_air(ax, flight)
    ax.plot(t, alt, color="tab:blue", lw=1.5, label="altitude above takeoff point")
    if flight["kill_t"] is not None:
        ax.axvline(flight["kill_t"], color="red", lw=1.5, label="kill switch")
    ax.set_ylabel("altitude [m]")
    ax.set_title(f"{name}: altitude and flight mode (grey = airborne)")
    ax.legend(loc="upper left", fontsize=8)
    ax.grid(alpha=0.3)

    # mode strip: one coloured block per flight mode
    changes = s["_mode_changes"] + [(float(t[-1]), None)]
    colours = {}
    palette = plt.get_cmap("tab10")
    for (t0, mode), (t1, _) in zip(changes[:-1], changes[1:]):
        if mode not in colours:
            colours[mode] = palette(len(colours))
        axm.axvspan(max(t0, t[0]), t1, color=colours[mode], alpha=0.6)
        if t1 - t0 > 0.08 * (t[-1] - t[0]):  # write the name if the block is wide enough
            axm.text((max(t0, t[0]) + t1) / 2, 0.5, mode, ha="center", va="center", fontsize=8)
    axm.set_yticks([])
    axm.set_ylabel("mode", rotation=0, ha="right", va="center")
    handles = [plt.Rectangle((0, 0), 1, 1, color=c, alpha=0.6) for c in colours.values()]
    axm.legend(handles, list(colours.keys()), fontsize=7, ncol=len(colours), loc="upper center",
               bbox_to_anchor=(0.5, -0.45), frameon=False)
    axm.set_xlabel("time since log start [s]")
    return savefig(fig, f"{name}_overview.png")


# ---------------------------------------------------------------------------
# 2. Attitude tracking
# ---------------------------------------------------------------------------
def attitude(ulog, flight, name):
    """Compare the attitude the controller asked for (setpoint) with the
    attitude the estimator measured. RMS error = sqrt(mean(error^2)): one number
    for 'how far off, on average' that punishes big errors more than small ones."""
    att = topic(ulog, "vehicle_attitude")
    sp = topic(ulog, "vehicle_attitude_setpoint")
    if att is None or sp is None:
        return {"note": "vehicle_attitude or vehicle_attitude_setpoint missing"}
    t = seconds(ulog, att["timestamp"])
    roll, pitch, yaw = quat_to_euler_deg(att["q[0]"], att["q[1]"], att["q[2]"], att["q[3]"])
    t_sp = seconds(ulog, sp["timestamp"])
    r_sp, p_sp, y_sp = quat_to_euler_deg(*(hold(t_sp, sp[f"q_d[{i}]"], t) for i in range(4)))

    err = {"roll": wrap180(r_sp - roll), "pitch": wrap180(p_sp - pitch), "yaw": wrap180(y_sp - yaw)}
    air = in_air(flight, t, settle=SETTLE_S)
    out = {f"rms_{k}_deg": r(rms(v[air])) for k, v in err.items()}
    out.update({f"max_abs_{k}_deg": r(np.abs(v[air]).max()) if air.any() else None for k, v in err.items()})
    out["log_rate_hz"] = r(1 / np.median(np.diff(t)), 0)

    fig, axs = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    for ax, lab, a, s_ in zip(axs, ["Roll", "Pitch", "Yaw"], [roll, pitch, yaw], [r_sp, p_sp, y_sp]):
        shade_air(ax, flight)
        ax.plot(t, s_, color="tab:orange", lw=1.2, label="setpoint")
        ax.plot(t, a, color="tab:blue", lw=1.0, label="estimated (actual)")
        k = lab.lower()
        ax.set_ylabel(f"{lab} [deg]")
        ax.set_title(f"{lab}: RMS tracking error while airborne = {out[f'rms_{k}_deg']} deg", fontsize=10)
        ax.grid(alpha=0.3)
        ax.legend(loc="upper right", fontsize=8)
    axs[-1].set_xlabel("time since log start [s]")
    fig.suptitle(f"{name}: attitude setpoint vs actual (grey = airborne)")
    savefig(fig, f"{name}_attitude.png")
    return out


# ---------------------------------------------------------------------------
# Hover detection (used by vibration, motors and hover-thrust sections)
# ---------------------------------------------------------------------------
def hover_mask_on(ulog, flight, t_query):
    """True where the drone was hovering (see HOVER_* settings at the top)."""
    lp = topic(ulog, "vehicle_local_position")
    t_lp = seconds(ulog, lp["timestamp"])
    ok = in_air(flight, t_lp, settle=SETTLE_S) & (np.abs(lp["vz"]) < HOVER_MAX_VZ)
    vxy_valid = lp["v_xy_valid"] > 0
    ok &= ~vxy_valid | (np.hypot(lp["vx"], lp["vy"]) < HOVER_MAX_VXY)
    att = topic(ulog, "vehicle_attitude")
    t_att = seconds(ulog, att["timestamp"])
    w, x, y, z = (att[f"q[{i}]"] for i in range(4))
    # tilt = angle between body z axis and vertical
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * (x * x + y * y), -1, 1)))
    ok &= hold(t_att, tilt, t_lp) < HOVER_MAX_TILT
    # not yawing: average yaw rate over ~1 s below the limit
    av = topic(ulog, "vehicle_angular_velocity")
    if av is not None:
        t_av = seconds(ulog, av["timestamp"])
        n = max(int(1.0 / np.median(np.diff(t_av))), 1)
        yaw_rate = np.convolve(np.degrees(av["xyz[2]"]), np.ones(n) / n, mode="same")
        ok &= np.abs(hold(t_av, yaw_rate, t_lp)) < HOVER_MAX_YAWRATE
    return hold(t_lp, ok.astype(float), t_query) > 0.5


# ---------------------------------------------------------------------------
# 3. Vibration
# ---------------------------------------------------------------------------
def vibration(ulog, flight, name):
    out = {}
    # (a) PX4's own vibration metric, per IMU
    vib_series = []
    for inst in range(4):
        ims = topic(ulog, "vehicle_imu_status", inst)
        if ims is None:
            continue
        t = seconds(ulog, ims["timestamp"])
        v = ims["accel_vibration_metric"]
        air = in_air(flight, t, settle=SETTLE_S)
        hov = hover_mask_on(ulog, flight, t)
        out[f"imu{inst}_vib_median_air"] = r(np.median(v[air])) if air.any() else None
        out[f"imu{inst}_vib_median_hover"] = r(np.median(v[hov])) if hov.any() else None
        out[f"imu{inst}_vib_max_air"] = r(v[air].max()) if air.any() else None
        # max anywhere in the log (includes landing impacts)
        out[f"imu{inst}_vib_max_log"] = r(v.max())
        out[f"imu{inst}_vib_max_log_t"] = r(t[np.argmax(v)], 1)
        # clipping counters are cumulative, so the change over the log = new clipping events
        clip = [int(ims[f"accel_clipping[{a}]"][-1]) - int(ims[f"accel_clipping[{a}]"][0]) for a in range(3)]
        out[f"imu{inst}_clipping_xyz"] = clip
        out[f"imu{inst}_rate_hz"] = r(1 / np.median(np.diff(t)), 1)
        vib_series.append((inst, t, v))

    def band(v):
        if v is None:
            return "n/a"
        return "green" if v < VIB_GREEN_MAX else ("orange" if v < VIB_ORANGE_MAX else "red")
    for inst in range(2):
        out[f"imu{inst}_band_hover"] = band(out.get(f"imu{inst}_vib_median_hover"))
        out[f"imu{inst}_band_air_max"] = band(out.get(f"imu{inst}_vib_max_air"))

    # (b) Raw accelerometer per axis from sensor_combined (the highest-rate
    #     accel data in this log). Vibration level per axis = RMS of the signal
    #     after removing slow motion (subtract a 0.5 s moving average).
    sc = topic(ulog, "sensor_combined")
    t = seconds(ulog, sc["timestamp"])
    acc = np.vstack([sc[f"accelerometer_m_s2[{i}]"] for i in range(3)]).T
    fs = 1 / np.median(np.diff(t))
    out["accel_log_rate_hz"] = r(fs, 0)
    win = max(int(0.5 * fs), 1)
    kernel = np.ones(win) / win
    hp = acc - np.vstack([np.convolve(acc[:, i], kernel, mode="same") for i in range(3)]).T
    hov = hover_mask_on(ulog, flight, t)
    for i, ax_name in enumerate("xyz"):
        if hov.sum() > fs:  # at least ~1 s of hover
            out[f"accel_{ax_name}_hp_rms_hover"] = r(rms(hp[hov, i]))
            lo, hi = np.percentile(hp[hov, i], [0.5, 99.5])
            out[f"accel_{ax_name}_p2p_hover"] = r(hi - lo)
        else:
            out[f"accel_{ax_name}_hp_rms_hover"] = None
            out[f"accel_{ax_name}_p2p_hover"] = None

    # (c) FFT / power spectrum during the longest hover stretch
    segs = contiguous_segments(t, hov, min_len_s=4.0)
    peaks = {}
    if segs:
        a, b = max(segs, key=lambda s: s[1] - s[0])
        out["fft_window_s"] = [r(a, 1), r(b, 1)]
        tu = np.arange(a, b, 1 / fs)  # resample to an even time grid (FFT needs that)
        nper = int(2 ** np.floor(np.log2(min(2 * fs, len(tu)))))  # ~1-2 s segments
        freqs = np.fft.rfftfreq(nper, 1 / fs)
        psd_all = []
        for i in range(3):
            sig = np.interp(tu, t, acc[:, i])
            # Welch method: average the spectrum of overlapping windowed chunks
            spec, n = np.zeros(len(freqs)), 0
            for s0 in range(0, len(sig) - nper + 1, nper // 2):
                chunk = sig[s0:s0 + nper]
                chunk = (chunk - chunk.mean()) * np.hanning(nper)
                spec += np.abs(np.fft.rfft(chunk)) ** 2
                n += 1
            psd = spec / max(n, 1)
            psd_all.append(psd)
            # top 3 local maxima above 5 Hz (below 5 Hz is just the drone moving)
            idx = [k for k in range(1, len(psd) - 1)
                   if freqs[k] > 5 and psd[k] > psd[k - 1] and psd[k] >= psd[k + 1]]
            # keep the 3 strongest peaks that are at least 8 Hz apart, so one
            # broad hump isn't reported three times
            chosen = []
            for k in sorted(idx, key=lambda k: psd[k], reverse=True):
                if all(abs(freqs[k] - freqs[c]) >= 8 for c in chosen):
                    chosen.append(k)
                if len(chosen) == 3:
                    break
            peaks["xyz"[i]] = [r(freqs[k], 1) for k in chosen]
        out["fft_peaks_hz"] = peaks
        out["nyquist_hz"] = r(fs / 2, 0)

        fig, ax = plt.subplots(figsize=(11, 4))
        for i, c in enumerate(["tab:red", "tab:green", "tab:blue"]):
            ax.semilogy(freqs, psd_all[i], color=c, lw=1, label=f"accel {'XYZ'[i]}  (peaks: {peaks['xyz'[i]]} Hz)")
        ax.set_xlabel("frequency [Hz]")
        ax.set_ylabel("power [relative, log scale]")
        ax.set_title(f"{name}: accelerometer spectrum while hovering, t={a:.0f}-{b:.0f}s "
                     f"(log rate {fs:.0f} Hz -> nothing above {fs/2:.0f} Hz is visible)", fontsize=10)
        ax.grid(alpha=0.3, which="both")
        ax.legend(fontsize=8)
        savefig(fig, f"{name}_accel_fft.png")
    else:
        out["fft_note"] = "no hover stretch of 4 s or more, FFT skipped"

    # Plot: raw accel per axis + PX4 vibration metric with Flight Review bands
    fig, axs = plt.subplots(4, 1, figsize=(11, 10), sharex=True)
    for i, (ax, c) in enumerate(zip(axs[:3], ["tab:red", "tab:green", "tab:blue"])):
        shade_air(ax, flight)
        ax.plot(t, acc[:, i], color=c, lw=0.5)
        ax.set_ylabel(f"accel {'XYZ'[i]} [m/s²]")
        ax.set_title(f"Raw accel {'XYZ'[i]}: hover vibration RMS = {out[f'accel_{chr(120+i)}_hp_rms_hover']} m/s², "
                     f"peak-to-peak = {out[f'accel_{chr(120+i)}_p2p_hover']} m/s²", fontsize=10)
        ax.grid(alpha=0.3)
    ax = axs[3]
    shade_air(ax, flight)
    ax.axhspan(0, VIB_GREEN_MAX, color="green", alpha=0.12)
    ax.axhspan(VIB_GREEN_MAX, VIB_ORANGE_MAX, color="orange", alpha=0.15)
    ax.axhspan(VIB_ORANGE_MAX, 15, color="red", alpha=0.12)
    for inst, tv, v in vib_series:
        ax.plot(tv, v, lw=1.5, marker=".", label=f"IMU {inst}")
    ax.set_ylim(0, max(12, max(v.max() for _, _, v in vib_series) * 1.1))
    ax.set_ylabel("vibration metric [m/s²]")
    ax.set_title("PX4 accel_vibration_metric with Flight Review bands (green < 4.9 < orange < 9.8 < red)", fontsize=10)
    ax.legend(fontsize=8, loc="upper left")
    ax.grid(alpha=0.3)
    ax.set_xlabel("time since log start [s]")
    fig.suptitle(f"{name}: vibration (grey = airborne)")
    savefig(fig, f"{name}_vibration.png")
    return out


# ---------------------------------------------------------------------------
# 4. Battery
# ---------------------------------------------------------------------------
def battery(ulog, flight, name):
    b = topic(ulog, "battery_status")
    if b is None:
        return {"note": "battery_status not logged"}
    t = seconds(ulog, b["timestamp"])
    V, I = b["voltage_v"], b["current_a"]
    cells = int(b["cell_count"][0]) or int(ulog.initial_parameters.get("BAT1_N_CELLS", 0))
    air = in_air(flight, t)
    out = {"cells": cells}

    # Resting voltage = before the first takeoff, while drawing little current
    t_to = flight["land_detector_takeoffs"][0]
    pre = (t < t_to) & (I < 3.0) & (V > 1)
    v_rest = float(np.median(V[pre])) if pre.any() else float(V[V > 1][0])
    out["v_rest"] = r(v_rest)
    out["v_min_air"] = r(V[air].min())
    i_at_min = float(I[air][np.argmin(V[air])])
    out["current_at_v_min"] = r(i_at_min, 1)
    out["sag_v"] = r(v_rest - V[air].min())  # voltage sag = rest voltage - lowest voltage under load
    out["v_end"] = r(V[V > 1][-1])
    out["i_mean_air"] = r(I[air].mean(), 1)
    out["i_max_air"] = r(I[air].max(), 1)

    # Per-cell voltages: an analog power module only measures the whole pack,
    # so voltage_cell_v is 0 here. Average-per-cell = pack voltage / cells.
    cellv = b["voltage_cell_v[0]"]
    out["per_cell_measured"] = bool(np.nanmax(cellv) > 0)
    if out["per_cell_measured"]:
        cv = np.vstack([b[f"voltage_cell_v[{i}]"] for i in range(cells)]).T
        out["min_cell_v"] = r(cv[air].min())
    out["min_avg_cell_v"] = r(V[air].min() / cells) if cells else None
    out["rest_avg_cell_v"] = r(v_rest / cells) if cells else None

    # mAh: discharged_mah counts up since the flight controller booted, so the
    # energy used *in this log* is last value minus first value.
    out["mah_used"] = r(b["discharged_mah"][-1] - b["discharged_mah"][0], 0)
    out["mah_counter_start"] = r(b["discharged_mah"][0], 0)
    out["px4_remaining_start_end_pct"] = [r(100 * b["remaining"][0], 0), r(100 * b["remaining"][-1], 0)]
    warn_names = {0: "none", 1: "low", 2: "critical", 3: "emergency", 4: "failed"}
    out["worst_warning"] = warn_names.get(int(b["warning"].max()), str(b["warning"].max()))

    # 5 V rail that powers the flight controller (from the power module)
    sp = topic(ulog, "system_power")
    if sp is not None:
        out["min_5v_rail"] = r(sp["voltage5v_v"].min())

    fig, axs = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
    for ax in axs:
        shade_air(ax, flight)
        ax.grid(alpha=0.3)
    axs[0].plot(t, V, color="tab:blue")
    axs[0].axhline(v_rest, color="0.4", ls="--", lw=1, label=f"rest {v_rest:.2f} V")
    axs[0].axhline(V[air].min(), color="tab:red", ls="--", lw=1, label=f"min under load {V[air].min():.2f} V")
    axs[0].set_ylabel("pack voltage [V]")
    axs[0].legend(fontsize=8)
    axs[0].set_title(f"Sag {out['sag_v']} V, lowest average cell {out['min_avg_cell_v']} V, "
                     f"{out['mah_used']} mAh used in this log", fontsize=10)
    axs[1].plot(t, I, color="tab:orange")
    axs[1].set_ylabel("current [A]")
    axs[1].set_xlabel("time since log start [s]")
    fig.suptitle(f"{name}: battery (grey = airborne)")
    savefig(fig, f"{name}_battery.png")
    return out


# ---------------------------------------------------------------------------
# 5. Motor balance
# ---------------------------------------------------------------------------
def motor_layout(ulog):
    """Read motor positions / spin directions from the control-allocation
    parameters. CA_ROTORn_PX > 0 = front, PY > 0 = right. KM sign = spin group
    (PX4's Quad X: motors 1 & 2 spin CCW (KM > 0), motors 3 & 4 spin CW)."""
    p = ulog.initial_parameters
    layout = []
    for i in range(4):
        px, py, km = p.get(f"CA_ROTOR{i}_PX", 0), p.get(f"CA_ROTOR{i}_PY", 0), p.get(f"CA_ROTOR{i}_KM", 0)
        pos = ("front" if px > 0 else "rear") + "-" + ("right" if py > 0 else "left")
        layout.append({"motor": i + 1, "pos": pos, "px": px, "py": py, "spin": "CCW" if km > 0 else "CW"})
    return layout


def motors(ulog, flight, name):
    am = topic(ulog, "actuator_motors")
    ao = topic(ulog, "actuator_outputs")
    if am is None:
        return {"note": "actuator_motors not logged"}
    t = seconds(ulog, am["timestamp"])
    M = np.vstack([am[f"control[{i}]"] for i in range(4)]).T  # 0..1 normalised motor command
    alive = np.ones(len(t), dtype=bool)
    if flight["kill_t"] is not None:  # after the kill switch the outputs are cut, ignore
        alive = t < flight["kill_t"]
    air = in_air(flight, t) & alive
    hov = hover_mask_on(ulog, flight, t) & alive
    layout = motor_layout(ulog)
    out = {"layout": layout, "hover_samples": int(hov.sum())}

    if hov.sum() < 20:
        out["note"] = "not enough hover data"
        return out
    mean = M[hov].mean(axis=0)
    avg = mean.mean()
    dev = (mean - avg) / avg  # how much harder each motor works than the average
    out["hover_mean_cmd"] = [r(x, 3) for x in mean]
    out["hover_dev_pct"] = [r(100 * x, 1) for x in dev]
    if ao is not None:
        t_ao = seconds(ulog, ao["timestamp"])
        hov_ao = hover_mask_on(ulog, flight, t_ao) & (t_ao < (flight["kill_t"] or 1e9))
        out["hover_mean_pwm_us"] = [r(ao[f"output[{i}]"][hov_ao].mean(), 0) for i in range(4)]
    out["flagged_motors"] = [i + 1 for i in range(4) if abs(dev[i]) > MOTOR_IMBALANCE_FLAG]

    # Group differences (positive = first group works harder)
    px = np.array([m["px"] for m in layout])
    py = np.array([m["py"] for m in layout])
    ccw = np.array([m["spin"] == "CCW" for m in layout])
    out["front_minus_rear"] = r(mean[px > 0].mean() - mean[px < 0].mean(), 3)
    out["right_minus_left"] = r(mean[py > 0].mean() - mean[py < 0].mean(), 3)
    out["ccw_minus_cw"] = r(mean[ccw].mean() - mean[~ccw].mean(), 3)

    # Saturation: fraction of airborne time a motor was commanded at (nearly) 100 %
    sat = (M >= 0.99).any(axis=1)
    out["saturated_pct_air"] = r(100 * sat[air].mean(), 1) if air.any() else None
    out["saturated_s"] = r(sat[air].sum() * np.median(np.diff(t)), 1) if air.any() else None

    fig, axs = plt.subplots(2, 1, figsize=(11, 7), gridspec_kw={"height_ratios": [2, 1]})
    ax = axs[0]
    shade_air(ax, flight)
    for i in range(4):
        ax.plot(t, M[:, i], lw=1, label=f"motor {i+1} ({layout[i]['pos']}, {layout[i]['spin']})")
    ax.set_ylabel("motor command [0-1]")
    ax.set_xlabel("time since log start [s]")
    ax.set_ylim(-0.02, 1.05)
    ax.legend(fontsize=8, ncol=2, loc="upper left")
    ax.grid(alpha=0.3)
    ax.set_title("Motor outputs (actuator_motors), grey = airborne", fontsize=10)
    ax = axs[1]
    bars = ax.bar([f"M{i+1}\n{layout[i]['pos']}\n{layout[i]['spin']}" for i in range(4)], mean,
                  color=["tab:red" if (i + 1) in out["flagged_motors"] else "tab:blue" for i in range(4)])
    ax.axhline(avg, color="k", ls="--", lw=1, label=f"mean {avg:.3f}")
    for bar_, d in zip(bars, dev):
        ax.text(bar_.get_x() + bar_.get_width() / 2, bar_.get_height(), f"{100*d:+.1f}%", ha="center", va="bottom", fontsize=9,
                bbox=dict(facecolor="white", edgecolor="none", pad=1))
    ax.set_ylim(0, max(mean) * 1.2)
    ax.set_ylabel("avg hover command")
    ax.set_title(f"Average output while hovering ({hov.sum()} samples); red = more than "
                 f"{100*MOTOR_IMBALANCE_FLAG:.0f}% from mean", fontsize=10)
    ax.legend(fontsize=8)
    fig.suptitle(f"{name}: motor balance")
    savefig(fig, f"{name}_motors.png")
    return out


def explain_motor_pattern(m):
    """Plain-English reading of the motor imbalance numbers."""
    if "hover_dev_pct" not in m:
        return "not enough hover data"
    notes = []
    fr, rl, cw = m["front_minus_rear"], m["right_minus_left"], m["ccw_minus_cw"]
    if abs(fr) > 0.02:
        notes.append(f"{'front' if fr > 0 else 'rear'} motors work {abs(fr):.3f} harder (CG toward the "
                     f"{'front' if fr > 0 else 'rear'}, or wind/forward tilt)")
    if abs(rl) > 0.02:
        notes.append(f"{'right' if rl > 0 else 'left'} motors work {abs(rl):.3f} harder (CG toward the "
                     f"{'right' if rl > 0 else 'left'})")
    if abs(cw) > 0.02:
        notes.append(f"{'CCW' if cw > 0 else 'CW'} pair works {abs(cw):.3f} harder (yaw imbalance: a twisted "
                     f"arm/tilted motor, or prop/motor differences between the two spin directions)")
    if not notes:
        notes.append("all groups within 0.02 of each other, balanced")
    return "; ".join(notes)


# ---------------------------------------------------------------------------
# 6. Hover throttle and thrust margin
# ---------------------------------------------------------------------------
def hover_thrust(ulog, flight, name, motor_out):
    out = {}
    p = ulog.initial_parameters
    out["THR_MDL_FAC"] = p.get("THR_MDL_FAC")
    out["MPC_THR_HOVER_param"] = p.get("MPC_THR_HOVER")

    # (a) PX4's own online hover-thrust estimator (hover_thrust_estimate topic)
    h = topic(ulog, "hover_thrust_estimate")
    if h is not None:
        t = seconds(ulog, h["timestamp"])
        ok = (h["valid"] > 0) & in_air(flight, t, settle=SETTLE_S) & np.isfinite(h["hover_thrust"])
        if ok.any():
            out["hte_median"] = r(np.median(h["hover_thrust"][ok]), 3)
            out["hte_range"] = [r(h["hover_thrust"][ok].min(), 3), r(h["hover_thrust"][ok].max(), 3)]

    # (b) Collective thrust the controller actually commanded while hovering
    ts = topic(ulog, "vehicle_thrust_setpoint")
    t = seconds(ulog, ts["timestamp"])
    hov = hover_mask_on(ulog, flight, t)
    if flight["kill_t"] is not None:
        hov &= t < flight["kill_t"]
    if hov.any():
        out["thrust_sp_hover_mean"] = r(np.mean(-ts["xyz[2]"][hov]), 3)  # z thrust is negative (up)

    hov_frac = out.get("hte_median", out.get("thrust_sp_hover_mean"))
    if hov_frac:
        # If thrust is proportional to the motor command (that's what PX4 assumes
        # when THR_MDL_FAC = 0), then max thrust / weight = 1 / hover fraction.
        out["tw_linear_model"] = r(1 / hov_frac, 2)
        # What-if: extra mass (as % of current all-up weight) that would push the
        # hover point up to X % throttle, with the same linear model.
        out["payload_whatif_pct"] = {f"{int(x*100)}%": r(100 * (x / hov_frac - 1), 0) for x in HOVER_WHATIF}

    # (c) Measured: if the pilot ever went to full throttle, the climb
    #     acceleration gives a *measured* lower bound on thrust-to-weight:
    #     T*cos(tilt) >= m*(g + a_up)   ->   T/W >= (g + a_up) / (g*cos(tilt))
    #     (lower bound because air drag on the climbing drone is ignored).
    am = topic(ulog, "actuator_motors")
    t_am = seconds(ulog, am["timestamp"])
    M = np.vstack([am[f"control[{i}]"] for i in range(4)]).T
    full = (M.mean(axis=1) >= FULL_THROTTLE_CMD) & in_air(flight, t_am)
    if flight["kill_t"] is not None:
        full &= t_am < flight["kill_t"]
    segs = contiguous_segments(t_am, full, min_len_s=0.3)
    if segs:
        a, b = max(segs, key=lambda s: s[1] - s[0])
        lp = topic(ulog, "vehicle_local_position")
        t_lp = seconds(ulog, lp["timestamp"])
        w = (t_lp >= a) & (t_lp <= b)
        a_up = -lp["az"][w]  # NED: az negative = accelerating upward
        att = topic(ulog, "vehicle_attitude")
        t_att = seconds(ulog, att["timestamp"])
        x, y = att["q[1]"], att["q[2]"]
        cos_tilt = hold(t_att, np.clip(1 - 2 * (x * x + y * y), 0.1, 1), t_lp[w])
        tw = (G + a_up) / (G * cos_tilt)
        w_am = (t_am >= a) & (t_am <= b)
        out["full_throttle_mean_cmd"] = r(M[w_am].mean(), 2)
        out["full_throttle_max_up_accel"] = r(np.max(a_up), 2)
        out["tw_measured_peak"] = r(np.max(tw), 2)
        out["climb_speed_during_full_throttle"] = [r(-lp["vz"][w][0], 1), r(-lp["vz"][w][-1], 1)]
        bat = topic(ulog, "battery_status")
        tb = seconds(ulog, bat["timestamp"])
        out["full_throttle_window_s"] = [r(a, 1), r(b, 1)]
        out["full_throttle_mean_up_accel"] = r(np.mean(a_up), 2)
        out["tw_measured_lower_bound"] = r(np.mean(tw), 2)
        out["voltage_during_full_throttle"] = r(np.mean(bat["voltage_v"][(tb >= a) & (tb <= b)]), 2)
    return out


# ---------------------------------------------------------------------------
# 7. Estimator (EKF2) and GPS health
# ---------------------------------------------------------------------------
def estimator(ulog, flight, name):
    out = {}
    sel = topic(ulog, "estimator_selector_status")
    prim = int(sel["primary_instance"][0]) if sel is not None else 0
    out["primary_ekf_instance"] = prim
    out["ekf_switches_in_log"] = int(len(set(sel["primary_instance"])) - 1) if sel is not None else None

    # Innovation test ratios: the EKF compares each new sensor reading with what
    # it predicted. ratio = (innovation^2) / (gate^2 * expected variance).
    # Below 1 = accepted; above 1 = the measurement is rejected (a "test failure").
    es = topic(ulog, "estimator_status", prim)
    t = seconds(ulog, es["timestamp"])
    air = in_air(flight, t)
    for k in ("vel_test_ratio", "pos_test_ratio", "hgt_test_ratio", "hdg_test_ratio"):
        v = es[k][air]
        v = v[np.isfinite(v)]
        out[f"max_{k}"] = r(v.max(), 3) if len(v) else None
        out[f"n_{k}_fail"] = int((v > 1).sum()) if len(v) else None
    out["filter_fault_flags"] = sorted(set(int(x) for x in es["filter_fault_flags"]))
    out["gps_check_fail_flags_air"] = sorted(set(int(x) for x in es["gps_check_fail_flags"][air]))

    # estimator_status_flags: explicit "measurement rejected" and fault booleans
    ef = topic(ulog, "estimator_status_flags", prim)
    t_ef = seconds(ulog, ef["timestamp"])
    air_ef = in_air(flight, t_ef)
    out["rejections_or_faults_in_air"] = [k for k in ef if (k.startswith("reject_") or k.startswith("fs_"))
                                          and ef[k][air_ef].max() > 0]
    out["dead_reckoning_in_air"] = bool(ef["cs_inertial_dead_reckoning"][air_ef].max() > 0)
    out["gps_fused_in_air"] = bool(ef["cs_gnss_pos"][air_ef].max() > 0) if "cs_gnss_pos" in ef else False

    # Height drift: the drone landed (within about a metre) where it took off,
    # so the altitude change between takeoff and the end of the log should be
    # ~0. Compare what the EKF, the barometer and the GPS each think it was.
    out["EKF2_HGT_REF"] = ulog.initial_parameters.get("EKF2_HGT_REF")  # 0 = baro, 1 = GPS
    t_to = flight["land_detector_takeoffs"][0]  # still on the ground at this moment
    lp = topic(ulog, "vehicle_local_position")
    t_lp = seconds(ulog, lp["timestamp"])
    t_end = t_lp[-1] - 0.5
    pick = lambda tt, vv, when: float(hold(tt, vv, np.array([when]))[0])
    out["height_change_takeoff_to_end_m"] = {
        "ekf": r(pick(t_lp, lp["z"], t_to) - pick(t_lp, lp["z"], t_end)),  # z is down, so flip sign
    }
    ad = topic(ulog, "vehicle_air_data")
    if ad is not None:
        t_ad = seconds(ulog, ad["timestamp"])
        out["height_change_takeoff_to_end_m"]["baro"] = r(pick(t_ad, ad["baro_alt_meter"], t_end) - pick(t_ad, ad["baro_alt_meter"], t_to))

    # GPS receiver quality
    g = topic(ulog, "vehicle_gps_position")
    if g is None:
        out["gps"] = "no GPS data in this log (vehicle_gps_position not logged: GPS not detected)"
    else:
        tg = seconds(ulog, g["timestamp"])
        ag = in_air(flight, tg)
        fix_names = {0: "none", 1: "none", 2: "2D", 3: "3D", 4: "DGPS", 5: "RTK float", 6: "RTK fixed"}
        out["gps"] = {
            "worst_fix_in_air": fix_names.get(int(g["fix_type"][ag].min()), str(g["fix_type"][ag].min())),
            "min_sats": int(g["satellites_used"][ag].min()),
            "max_sats": int(g["satellites_used"][ag].max()),
            "max_eph_m": r(g["eph"][ag].max()),  # horizontal position accuracy estimate
            "max_epv_m": r(g["epv"][ag].max()),  # vertical position accuracy estimate
            "max_hdop": r(g["hdop"][ag].max()),
            "max_jamming": int(g["jamming_indicator"][ag].max()) if "jamming_indicator" in g else None,
        }
        out["height_change_takeoff_to_end_m"]["gps"] = r(pick(tg, g["altitude_msl_m"], t_end) - pick(tg, g["altitude_msl_m"], t_to))

    fig, ax = plt.subplots(figsize=(11, 4))
    shade_air(ax, flight)
    for k, c in [("vel_test_ratio", "tab:blue"), ("pos_test_ratio", "tab:green"),
                 ("hgt_test_ratio", "tab:orange"), ("hdg_test_ratio", "tab:purple")]:
        if np.isfinite(es[k]).any():
            ax.plot(t, es[k], color=c, lw=1, label=k.replace("_test_ratio", ""))
    ax.axhline(1.0, color="red", ls="--", lw=1, label="rejection limit (1.0)")
    ax.set_ylim(0, 1.2)
    ax.set_ylabel("innovation test ratio")
    ax.set_xlabel("time since log start [s]")
    ax.set_title(f"{name}: EKF innovation test ratios, primary instance {prim} (grey = airborne)", fontsize=10)
    ax.legend(fontsize=8, ncol=5, loc="upper left")
    ax.grid(alpha=0.3)
    savefig(fig, f"{name}_ekf.png")
    return out


# ---------------------------------------------------------------------------
# RC / failsafe diagnosis (explains *why* a failsafe happened)
# ---------------------------------------------------------------------------
def failsafes(ulog):
    """List failsafe flags that turned on during the log, and for an RC loss,
    check what the throttle channel was doing at that moment."""
    ff = topic(ulog, "failsafe_flags")
    t = seconds(ulog, ff["timestamp"])
    out = []
    for k in ff:
        if k == "timestamp" or ff[k].dtype.kind not in "iub":
            continue
        v = ff[k]
        on = np.where((v[1:] > 0) & (v[:-1] == 0))[0] + 1
        for i in on:
            item = {"flag": k, "t": r(t[i], 1), "value": int(v[i])}
            if k == "manual_control_signal_lost":
                rc = topic(ulog, "input_rc")
                p = ulog.initial_parameters
                ch = int(p.get("RC_MAP_THROTTLE", 3)) - 1
                trc = seconds(ulog, rc["timestamp"])
                after = trc >= t[i] - 0.6
                item["throttle_pwm_after"] = int(rc[f"values[{ch}]"][after][0])
                item["RC_FAILS_THR"] = int(p.get("RC_FAILS_THR", 0))
                item["receiver_frames_still_arriving"] = bool(rc["rc_lost"][after].max() == 0)
            out.append(item)
    return out


# ---------------------------------------------------------------------------
# Cross-log comparison plots
# ---------------------------------------------------------------------------
def comparison_plots(results):
    flights = [k for k, v in results.items() if v["summary"]["is_flight"]]
    if not flights:
        return
    short = [k.split("_")[1] for k in flights]  # "log_82_..." -> "82"

    fig, axs = plt.subplots(1, 3, figsize=(14, 4))
    # vibration
    vals = [results[k]["vibration"].get("imu0_vib_median_hover") for k in flights]
    mx = [results[k]["vibration"].get("imu0_vib_max_air") for k in flights]
    ax = axs[0]
    ax.axhspan(0, VIB_GREEN_MAX, color="green", alpha=0.12)
    ax.axhspan(VIB_GREEN_MAX, VIB_ORANGE_MAX, color="orange", alpha=0.15)
    ax.axhspan(VIB_ORANGE_MAX, 12, color="red", alpha=0.12)
    ax.bar(short, [v or 0 for v in vals], color="tab:blue", label="median while hovering")
    ax.scatter(short, [v or 0 for v in mx], color="k", marker="v", zorder=3, label="max while airborne")
    ax.set_ylim(0, 12)
    ax.set_title("IMU 0 vibration metric [m/s²]")
    ax.set_xlabel("log")
    ax.legend(fontsize=8)
    # hover thrust
    ax = axs[1]
    hv = [results[k]["hover"].get("hte_median") or 0 for k in flights]
    ax.bar(short, hv, color="tab:orange")
    for i, v in enumerate(hv):
        ax.text(i, v, f"{v:.2f}", ha="center", va="bottom")
    ax.set_ylim(0, 1)
    ax.set_title("PX4 hover thrust estimate (0-1)")
    ax.set_xlabel("log")
    # motor deviation
    ax = axs[2]
    width = 0.2
    for j in range(4):
        dv = [(results[k]["motors"].get("hover_dev_pct") or [0] * 4)[j] for k in flights]
        ax.bar(np.arange(len(flights)) + (j - 1.5) * width, dv, width, label=f"M{j+1}")
    ax.axhline(100 * MOTOR_IMBALANCE_FLAG, color="red", ls="--", lw=1)
    ax.axhline(-100 * MOTOR_IMBALANCE_FLAG, color="red", ls="--", lw=1)
    ax.set_xticks(np.arange(len(flights)), short)
    ax.set_title("Motor hover output vs mean [%]")
    ax.set_xlabel("log")
    ax.legend(fontsize=8, ncol=4)
    for a in axs:
        a.grid(alpha=0.3, axis="y")
    fig.suptitle("Comparison across flights")
    savefig(fig, "compare_flights.png")


# ---------------------------------------------------------------------------
# Report writing
# ---------------------------------------------------------------------------
def param_diff(a, b):
    """Parameters that differ between two logs (skipping calibration values,
    device IDs and counters that change on their own)."""
    skip = ("CAL_", "TC_", "SENS_BOARD_", "LND_FLIGHT_T", "COM_FLIGHT_UUID")
    keys = sorted(set(a) | set(b))
    return {k: (a.get(k), b.get(k)) for k in keys
            if a.get(k) != b.get(k) and not k.startswith(skip) and "ID" not in k}


def fmt(v, unit=""):
    return "n/a" if v is None else f"{v}{unit}"


def write_report(results):
    os.makedirs(RESULTS_DIR, exist_ok=True)
    L = []
    L.append("# Flight log results (generated by analyze_flights.py)\n")
    L.append("## Summary\n")
    L.append("| Log | Counted as flight? | Lift-off to landing [s] | Airborne [s] | Land detector early by [s] | False takeoff detections | Modes used (s) | Max alt [m] | "
             "Horiz. path [m] | Max dist from takeoff [m] | Vertical travel [m] | How it ended |")
    L.append("|---|---|---|---|---|---|---|---|---|---|---|---|")
    for k, v in results.items():
        s = v["summary"]
        modes = ", ".join(f"{m} ({t})" for m, t in s["modes"].items())
        L.append(f"| {k} | {'yes' if s['is_flight'] else 'NO (ground test / too short)'} | {s['takeoff_to_landing_s']} | "
                 f"{s['airborne_s']} | {s['land_detector_lead_s']} | {s['false_takeoff_detections'] or 'none'} | {modes} | {fmt(s['max_alt_m'])} | {fmt(s['horiz_path_m'])} | "
                 f"{fmt(s['max_horiz_from_takeoff_m'])} | {fmt(s['vert_path_m'])} | {s['ended_by']} |")

    L.append("\n## Warnings and errors logged\n")
    for k, v in results.items():
        L.append(f"**{k}**")
        if not v["summary"]["messages"]:
            L.append("- none")
        for txt, m in v["summary"]["messages"].items():
            L.append(f"- t={m['first_t']} s  {m['level']}: {txt}" + (f"  (x{m['count']})" if m["count"] > 1 else ""))
        for f in v["failsafes"]:
            L.append(f"- failsafe flag `{f['flag']}` set at t={f['t']} s" +
                     (f" (throttle channel {f['throttle_pwm_after']} us < RC_FAILS_THR {f['RC_FAILS_THR']} us, "
                      f"receiver frames still arriving: {f['receiver_frames_still_arriving']})" if "throttle_pwm_after" in f else ""))
        L.append("")

    flights = {k: v for k, v in results.items() if v["summary"]["is_flight"]}

    L.append("## Attitude tracking (RMS error while airborne, deg)\n")
    L.append("| Log | Roll | Pitch | Yaw | Max abs roll | Max abs pitch | Max abs yaw |")
    L.append("|---|---|---|---|---|---|---|")
    for k, v in flights.items():
        a = v["attitude"]
        L.append(f"| {k} | {a['rms_roll_deg']} | {a['rms_pitch_deg']} | {a['rms_yaw_deg']} | "
                 f"{a['max_abs_roll_deg']} | {a['max_abs_pitch_deg']} | {a['max_abs_yaw_deg']} |")

    L.append("\n## Vibration\n")
    L.append("| Log | IMU0 metric, hover median [m/s²] | Band | IMU0 max airborne | IMU0 max in log (t) | IMU1 hover median | IMU1 band | IMU1 max airborne | "
             "Accel HP RMS x/y/z hover [m/s²] | Clipping IMU0 x/y/z | FFT peaks x / y / z [Hz] |")
    L.append("|---|---|---|---|---|---|---|---|---|---|---|")
    for k, v in flights.items():
        b = v["vibration"]
        pk = b.get("fft_peaks_hz", {})
        L.append(f"| {k} | {b['imu0_vib_median_hover']} | {b['imu0_band_hover']} | {b['imu0_vib_max_air']} | "
                 f"{b['imu0_vib_max_log']} (t={b['imu0_vib_max_log_t']}) | {b.get('imu1_vib_median_hover')} | {b.get('imu1_band_hover')} | {b.get('imu1_vib_max_air')} | "
                 f"{b['accel_x_hp_rms_hover']} / {b['accel_y_hp_rms_hover']} / {b['accel_z_hp_rms_hover']} | "
                 f"{b['imu0_clipping_xyz']} | {pk.get('x')} / {pk.get('y')} / {pk.get('z')} |")

    L.append("\n## Battery\n")
    L.append("| Log | Rest V | Min V in air | Sag [V] | Current at min V [A] | Lowest avg cell [V] | Mean / max current [A] | "
             "mAh used | Worst PX4 warning | Min 5 V rail [V] |")
    L.append("|---|---|---|---|---|---|---|---|---|---|")
    for k, v in flights.items():
        b = v["battery"]
        L.append(f"| {k} | {b['v_rest']} | {b['v_min_air']} | {b['sag_v']} | {b['current_at_v_min']} | {b['min_avg_cell_v']} | "
                 f"{b['i_mean_air']} / {b['i_max_air']} | {b['mah_used']} | "
                 f"{b['worst_warning']} | {b.get('min_5v_rail')} |")

    L.append("\n## Motor balance (average command while hovering, 0-1)\n")
    L.append("| Log | M1 | M2 | M3 | M4 | Deviation from mean [%] | Flagged (>5%) | Front-rear | Right-left | CCW-CW | "
             "Time at 100% [s] | Reading |")
    L.append("|---|---|---|---|---|---|---|---|---|---|---|---|")
    for k, v in flights.items():
        m = v["motors"]
        if "hover_mean_cmd" not in m:
            L.append(f"| {k} | n/a |||||||||||")
            continue
        L.append(f"| {k} | " + " | ".join(str(x) for x in m["hover_mean_cmd"]) +
                 f" | {m['hover_dev_pct']} | {m['flagged_motors'] or 'none'} | {m['front_minus_rear']} | "
                 f"{m['right_minus_left']} | {m['ccw_minus_cw']} | {m['saturated_s']} | {explain_motor_pattern(m)} |")
    lay = next(iter(results.values()))["motors"].get("layout", [])
    L.append("\nMotor layout from CA_ROTOR params: " + ", ".join(f"M{m['motor']} {m['pos']} {m['spin']}" for m in lay))

    L.append("\n## Hover throttle and thrust margin\n")
    L.append("| Log | PX4 hover estimate (median) | Range | Thrust setpoint in hover | T/W if thrust is linear | "
             "Payload what-if (+% weight to reach 70% / 80% hover) | Measured full-throttle T/W (lower bound) |")
    L.append("|---|---|---|---|---|---|---|")
    for k, v in flights.items():
        h = v["hover"]
        w = h.get("payload_whatif_pct", {})
        meas = (f"mean {h['tw_measured_lower_bound']}, peak {h['tw_measured_peak']} (t={h['full_throttle_window_s']} s, "
                f"motor cmd {h['full_throttle_mean_cmd']}, up-accel mean {h['full_throttle_mean_up_accel']} / peak "
                f"{h['full_throttle_max_up_accel']} m/s², climb {h['climb_speed_during_full_throttle']} m/s, "
                f"{h['voltage_during_full_throttle']} V)" if "tw_measured_lower_bound" in h else "no full-throttle moment")
        L.append(f"| {k} | {h.get('hte_median')} | {h.get('hte_range')} | {h.get('thrust_sp_hover_mean')} | "
                 f"{h.get('tw_linear_model')} | {w.get('70%')} / {w.get('80%')} | {meas} |")

    L.append("\n## Estimator (EKF2) and GPS\n")
    L.append("| Log | Max test ratio vel / pos / hgt / hdg | Ratios > 1 (rejections) | Reject/fault flags in air | "
             "Dead reckoning in air | GPS |")
    L.append("|---|---|---|---|---|---|")
    for k, v in flights.items():
        e = v["ekf"]
        nf = sum((e[f"n_{x}_test_ratio_fail"] or 0) for x in ("vel", "pos", "hgt", "hdg"))
        g = e["gps"]
        gs = g if isinstance(g, str) else (f"fix {g['worst_fix_in_air']}, {g['min_sats']}-{g['max_sats']} sats, "
                                            f"eph <= {g['max_eph_m']} m, epv <= {g['max_epv_m']} m, hdop <= {g['max_hdop']}")
        L.append(f"| {k} | {e['max_vel_test_ratio']} / {e['max_pos_test_ratio']} / {e['max_hgt_test_ratio']} / "
                 f"{e['max_hdg_test_ratio']} | {nf} | {e['rejections_or_faults_in_air'] or 'none'} | "
                 f"{e['dead_reckoning_in_air']} | {gs} |")

    L.append("\n## Height drift (altitude change from takeoff to end of log; should be ~0 when it lands where it took off)\n")
    L.append("| Log | EKF2_HGT_REF (0 = baro, 1 = GPS) | EKF [m] | Baro [m] | GPS [m] | Max distance from takeoff [m] |")
    L.append("|---|---|---|---|---|---|")
    for k, v in flights.items():
        h = v["ekf"]["height_change_takeoff_to_end_m"]
        L.append(f"| {k} | {v['ekf']['EKF2_HGT_REF']} | {h.get('ekf')} | {h.get('baro')} | {fmt(h.get('gps'))} | "
                 f"{fmt(v['summary']['max_horiz_from_takeoff_m'])} |")

    L.append("\n## Parameter changes between consecutive logs\n")
    names = list(results.keys())
    for a, b in zip(names[:-1], names[1:]):
        d = param_diff(results[a]["_params"], results[b]["_params"])
        L.append(f"- {a} -> {b}: " + (", ".join(f"`{k}` {x} -> {y}" for k, (x, y) in d.items()) or "no changes"))

    text = "\n".join(L) + "\n"
    with open(os.path.join(RESULTS_DIR, "summary.md"), "w", encoding="utf-8") as f:
        f.write(text)

    # Full machine-readable results (drop private plotting arrays starting with "_")
    def clean(o):
        if isinstance(o, dict):
            return {k: clean(v) for k, v in o.items() if not str(k).startswith("_")}
        if isinstance(o, (list, tuple)):
            return [clean(x) for x in o]
        if isinstance(o, (np.integer,)):
            return int(o)
        if isinstance(o, (np.floating,)):
            return float(o) if np.isfinite(o) else None
        if isinstance(o, float) and not np.isfinite(o):
            return None
        return o
    with open(os.path.join(RESULTS_DIR, "metrics.json"), "w", encoding="utf-8") as f:
        json.dump(clean(results), f, indent=2)
    return text


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------
def analyze(path):
    name = os.path.splitext(os.path.basename(path))[0]
    # keep "log_82" style short names for files: log_82_2026-12-3-17-36-18 -> log_82
    short = "_".join(name.split("_")[:2])
    ulog = ULog(path)
    flight = flight_phases(ulog)
    res = {"file": os.path.basename(path), "_params": dict(ulog.initial_parameters)}
    res["summary"] = summary(ulog, flight, short)
    res["failsafes"] = failsafes(ulog)
    plot_overview(short, flight, res["summary"])
    if not res["summary"]["is_flight"]:
        print(f"  {short}: airborne {res['summary']['airborne_s']} s / max alt {res['summary']['max_alt_m']} m "
              f"-> treated as a ground test, left out of flight stats")
        return short, res
    res["attitude"] = attitude(ulog, flight, short)
    res["vibration"] = vibration(ulog, flight, short)
    res["battery"] = battery(ulog, flight, short)
    res["motors"] = motors(ulog, flight, short)
    res["hover"] = hover_thrust(ulog, flight, short, res["motors"])
    res["ekf"] = estimator(ulog, flight, short)
    return short, res


def log_number(path):
    """log_82_2026-12-3-17-36-18.ulg -> 82, so logs sort 9, 10, 100 and not 10, 100, 9."""
    m = re.match(r"log_(\d+)", os.path.basename(path))
    return int(m.group(1)) if m else 0


def main(argv):
    # Windows consoles sometimes can't print characters like "²"; don't crash on that
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")
    paths = []
    for a in argv:
        paths.extend(sorted(glob(a)) or [a])  # also works on Windows shells that don't expand *.ulg
    if not paths:
        print(__doc__)
        return 1
    paths.sort(key=log_number)
    # Each log is independent, so work on several at once (half the CPU cores)
    results = {}
    with Pool(min(len(paths), max(1, cpu_count() // 2))) as pool:
        for k, res in pool.imap(analyze, paths):
            print(f"analysed {k}")
            results[k] = res
    comparison_plots(results)
    print()
    print(write_report(results))
    print(f"plots written to {PLOT_DIR}/, tables to {RESULTS_DIR}/summary.md and {RESULTS_DIR}/metrics.json")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
