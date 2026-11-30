#!/usr/bin/env python3
"""plant_fit_cl.py robot|eval|search|show -- the CLOSED-LOOP plant fit (real2sim, 2026-11-25 night, round 2).

tools/plant_fit.py fits the plant on 0.3 s open-loop windows; its fitted plant predicted the next 0.3 s better and still did not WALK
like the robot (results/PLANT_FIT_2026-11-25.md). This tool fits on what the operator asks of the sim: "does the sim behave like the
bag". One trial = ONE parameter vector, replayed closed loop (tools/replay_run.sh: the same policy, the same command timeline, the
lock-step rig) on a few robot runs; the score compares the sim's whole run with the robot's, the same statistic on both sides:

    group     per                          statistic (as the robot REPORTS it: IMU + mount error, encoders + offsets)    scale s
    tilt      every block (bal/stand/move) mean roll, mean pitch (deg)                                                   0.5
    sway      every block                  std of roll, of pitch (deg)                                                   0.3
    drift     moving blocks                body-frame velocity forward / left (m/s); yaw rate (deg/s)                    0.03 ; 2.0
    posture   balance + stand blocks       mean of each of the 12 leg joints (rad)                                       0.02
    stops     after each moving block      steps taken in the 4 s after the command drops to zero (lift-offs > 1.5 cm)   1.5
    trace     every second of the run      the 1 s mean of roll, of pitch (deg)                                          1.0

    J_run = sum_g w_g mean_k min(((sim_k - robot_k) / s_g)^2, 16) / sum_g w_g        w = tilt 1, sway .5, drift 1, posture .5, stops .5, trace 1
    J     = mean over the trial's runs of J_run          (a sim that falls where the robot stood scores 16 on everything after the fall)

Worked: the robot leans +1.4 deg into a right step, the sim -0.3 -> ((-0.3 - 1.4) / 0.5)^2 = 11.6 on that one tilt entry.
Read-outs per run, not in J: Pearson r and rmse of the 1 s roll trace over the moving seconds (the "correlation coefficient"),
the lean into the sideways step L = (roll_right - roll_left) / 2, the steps after a stop (median / max).

The plant vector = plant_fit.py's motor / contact / CoM parameters + 12 leg encoder offsets + the IMU's mount rotation + load flex
(ankle pitch, ankle roll, hip roll). Search: Optuna CMA-ES, N trials in parallel on the replay rigs (instances 40..51), launches
>= GAP_S apart, none while tools/exam.sh runs.

  PY=~/Projects/robot_projects/venvs/plantfit/bin/python
  $PY tools/plant_fit_cl.py robot                                   # the robot side of every run (cached, logs/plant_fit_cl/robot_*.json)
  $PY tools/plant_fit_cl.py eval --params stock --runs 1125a --tag s0 --keep
  $PY tools/plant_fit_cl.py search --tag cl1 --runs 1125a,surg2,cover,t58 --until 06:15 --par 3
  $PY tools/plant_fit_cl.py show --tag cl1
"""
import argparse
import concurrent.futures as cf
import json
import math
import os
import shutil
import subprocess
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
ROOT = os.path.abspath(os.path.join(HERE, ".."))
OUT = os.path.join(ROOT, "logs", "plant_fit_cl")
LR = os.path.join(ROOT, "logs", "replay")
H12 = os.path.abspath(os.path.join(ROOT, "..", "unitree_robots", "h1_2"))
BAGS = os.path.expanduser("~/robot_bags")
RECS = os.path.expanduser("~/robot_recordings")

# run -> (stamp, the rig's name of the walk policy if it differs from the robot's)
RUNS = {
    "1125a": ("2026-11-25_103646_balance_lm7t_t58w_surg", ""), "1125b": ("2026-11-25_105234_balance_lm7t_t58w_surg", ""),
    "uni": ("2026-11-24_114159_balance_lm7t_enc02_uni", ""), "uni25": ("2026-11-25_162445_balance_lm7t_enc02_uni", ""),
    "cover": ("2026-11-24_160401_balance_lm7t_enc02_cover", ""), "surg1": ("2026-11-24_161335_balance_lm7t_t58w_surg", ""),
    "surg2": ("2026-11-24_161813_balance_lm7t_t58w_surg", ""), "enc02": ("2026-11-23_091854_balance_lm7s_enc02", ""),
    "t58": ("2026-11-23_092509_balance_s5_t58", "s5_stillness_t58"), "t94": ("2026-11-23_105404_balance_s5_t94", "s5_stillness_t94"),
    "t28w": ("2026-11-20_165257_balance_lm7r_encup_t28w", ""),
    # 2026-11-26: the operator's stop-set runs (fresh test data; the robot walked into the safety rope at the end of some blocks)
    "1126a": ("2026-11-26_114702_balance_lm7t_t58w_surg", ""), "1126b": ("2026-11-26_115957_balance_lm7t_t58w_surg", ""),
    # 2026-11-30 (s6 policies on the robot, cap 1.0; pc4 was off: no bags yet -> scored from the tab log, tab_features)
    "1130t44": ("2026-11-30_090415_balance_s6_t44", ""), "1130cov": ("2026-11-30_093137_balance_s6_seed_cover", ""),
    "1130surg": ("2026-11-30_093913_balance_s6_seed_surgical", ""),
}
# windows (s on the replay clock) where something outside the robot acted on it, so no sim can match: (start, end) per run.
# 1126a (operator 2026-11-26: "the rope helped there ... take those out"): the safety rope at the end of three sideways blocks --
# left 0.2 slows from 0.21 to 0.09 m/s at 68.2 s; left 0.1 and right 0.1 slow down and then stand still without one foot lift.
EXCL = {"1126a": [(68.2, 71.40), (144.0, 153.66), (164.0, 171.52)]}
LEG = ["hy", "hp", "hr", "kn", "ap", "ar"]
ENC = [f"enc_{j}_{s}" for s in "lr" for j in LEG]                       # SDK motor order 0..11

# the full vector with its stock value; SPACE = what the closed-loop search moves (low, high)
STOCK = {"fric_hip": 0.2, "fric_knee": 0.2, "fric_ankle": 0.2, "loss_hip": 0.0, "loss_ka": 0.0, "damp_scale": 1.0, "arm_scale": 1.0,
         "lr_ratio": 1.0, "delay_ms": 4.0, "com_x": 0.0, "com_y": 0.0, "foot_mu": 1.0, "contact_tc": 0.02, "contact_dr": 1.0, "imu_roll": 0.0, "imu_pitch": 0.0,
         "flex_ap": 0.0, "flex_ar": 0.0, "flex_hr": 0.0, "stic_hip": 0.0, "stic_ka": 0.0, **{k: 0.0 for k in ENC},
         # 2026-11-26 day: joint play (rad, the free band's half-width), motor gain error, link masses (scale)
         "play_ap": 0.0, "play_ar": 0.0, "play_hr": 0.0, "gain_hip": 1.0, "gain_knee": 1.0, "gain_ankle": 1.0, "mass_leg": 1.0, "mass_torso": 1.0}
HIPF = ("fric_hy", "fric_hp", "fric_hr")      # the hip friction per joint (2026-11-26 day); absent = fric_hip on all three


def full(p):
    """a vector with every key: stock where it says nothing, and the three hip frictions from fric_hip if it does not split them"""
    q = {**STOCK, **(p or {})}
    for k in HIPF:
        q.setdefault(k, q["fric_hip"])
    return q


# round 1's open-loop fit, the motor / contact part (its geometry part made the closed loop worse and is left to this search)
V1MOT = {**STOCK, "fric_hip": 2.575, "fric_knee": 0.065, "fric_ankle": 0.034, "loss_hip": 0.0735, "loss_ka": 0.1388, "damp_scale": 0.557,
         "arm_scale": 1.132, "delay_ms": 6.46, "foot_mu": 1.187, "contact_tc": 0.00559}
SPACE = {"fric_hip": (0.0, 8.0), "loss_hip": (0.0, 0.3), "loss_ka": (0.0, 0.3), "delay_ms": (3.0, 13.0), "com_x": (-0.03, 0.03), "com_y": (-0.03, 0.03),
         "imu_roll": (-0.035, 0.035), "imu_pitch": (-0.035, 0.035), "flex_ap": (0.0, 0.004), "flex_ar": (0.0, 0.008), "flex_hr": (0.0, 0.002), "stic_hip": (0.0, 0.4), "stic_ka": (0.0, 0.4),
         "contact_tc": (0.004, 0.016), "fric_knee": (0.0, 4.0), "fric_ankle": (0.0, 3.0), "damp_scale": (0.0, 1.5),
         "fric_hy": (0.0, 8.0), "fric_hp": (0.0, 8.0), "fric_hr": (0.0, 8.0), "play_ap": (0.0, 0.03), "play_ar": (0.0, 0.03), "play_hr": (0.0, 0.03),
         "gain_hip": (0.8, 1.4), "gain_knee": (0.8, 1.4), "gain_ankle": (0.8, 1.4), "mass_leg": (0.85, 1.15), "mass_torso": (0.9, 1.1),
         **{k: ((-0.10, 0.10) if "_ap_" in k else (-0.06, 0.06)) for k in ENC}}

SCALE = {"tilt": 0.5, "sway": 0.3, "drift": 0.03, "yawrate": 2.0, "posture": 0.02, "stops": 1.5, "rock": 1.5, "trace": 1.0, "rate": 0.6, "lift": 1.0, "rest": 0.5}
WEIGHT = {"tilt": 1.0, "sway": 0.5, "drift": 1.0, "posture": 0.5, "stops": 1.0, "trace": 1.0, "gait": 1.0, "rest": 1.0}
GROUP = {"yawrate": "drift", "rock": "stops", "rate": "gait", "lift": "gait"}       # a statistic with its own scale -> the group it is weighed in
CAP_E2 = 16.0
SLOTS = tuple(range(40, 52))
GAP_S = 8.0
_kin_lock = threading.Lock()
_kin = [None]


def cap_of(run):
    import plant_fit as pf
    return pf.cap_frac_of("bag_" + RUNS[run][0])


def plan_of(run):
    return os.path.join(RECS, "tabs_" + RUNS[run][0], "replay_plan.json")


def quat_x(a):
    return np.array([math.cos(a / 2), math.sin(a / 2), 0.0, 0.0])


def quat_y(a):
    return np.array([math.cos(a / 2), 0.0, math.sin(a / 2), 0.0])


def enc_vec(p):
    """the 27 encoder zero offsets (reported = true + offset) of a parameter vector; round 1's two left-minus-right names still work"""
    o = np.zeros(27)
    for i, k in enumerate(ENC):
        o[i] = p.get(k, 0.0)
    d = p.get("enc_pitch_d", 0.0); o[4] += d / 2; o[10] -= d / 2
    d = p.get("enc_hroll_d", 0.0); o[2] += d / 2; o[8] -= d / 2
    return o


# ── the statistics of one run, the same code for the robot and the sim ───────────────────────────────────────────────────────────
def feet_z(Q):
    """per-foot lowest sole height above the lower foot (m): FK from the pelvis attitude + joints"""
    import replay_robot as rr
    with _kin_lock:
        if _kin[0] is None:
            _kin[0] = rr.Kin()
        z = np.array([[f[0] for f in _kin[0].feet(Q[k, 3:7], Q[k, 7:34])] for k in range(len(Q))])
    return z - z.min(axis=1, keepdims=True)


def features(t, Q, imu, Qfk, segs, t_end, excl=()):
    """t[n] replay clock (0 = the policy switch), Q[n, 34] pelvis xyz + quat + the REPORTED joints, imu[n, 4] the REPORTED IMU quat,
    Qfk = the qpos the feet's FK uses (robot: the same; sim: the true one) -> {key: value}, key = group|block|phase|name.
    excl = [(start, end)] (EXCL): a moving block is cut at the window's start (its statistics end there, its stop is not scored) and
    the trace skips the window's seconds -- for the robot AND the sim, so both sides keep the same keys."""
    import bag_read as br
    import replay_align as ra
    import replay_fitted as rf
    roll, pitch = br.lean_of(imu)
    x, y, psi = Q[:, 0], Q[:, 1], np.unwrap(br.yaw_of(Q[:, 3:7]))
    z = feet_z(Qfk)
    up = z > 0.015
    F = {}
    blocks = [["balance", -6.0, -0.5, None]] + ra.blocks_of(segs)
    rest = []                                                            # (roll, pitch) the robot settles at in each stand after a walk
    moving = [b for b in blocks if b[0] not in ("balance", "stand")]
    for i, (p, b0, b1, _) in enumerate(blocks):
        if b1 > t_end + 1e-6:
            break
        still = p in ("balance", "stand")
        a = b0 if p == "balance" else (b0 + 2.5 if still else b0 + 0.5)
        be = b1 if still else min([xa for xa, _ in excl if b0 < xa < b1] or [b1])      # a moving block ends where an excluded window starts
        if be - a < (1.5 if still else 1.0):
            continue
        k = (t >= a) & (t < be)
        if k.sum() < 25:
            continue
        F[f"tilt|{i}|{p}|roll"], F[f"tilt|{i}|{p}|pitch"] = float(roll[k].mean()), float(pitch[k].mean())
        F[f"sway|{i}|{p}|roll"], F[f"sway|{i}|{p}|pitch"] = float(roll[k].std()), float(pitch[k].std())
        if still:
            if p == "stand":
                rest.append((F[f"tilt|{i}|{p}|roll"], F[f"tilt|{i}|{p}|pitch"]))
            for j in range(12):
                F[f"posture|{i}|{p}|q{j}"] = float(Q[k, 7 + j].mean())
            continue
        dr = rf.body_drift(t, x, y, psi, a, be)
        if dr is not None:
            F[f"drift|{i}|{p}|fwd"], F[f"drift|{i}|{p}|left"] = dr
            F[f"yawrate|{i}|{p}|wz"] = float(np.degrees(np.interp(be, t, psi) - np.interp(a, t, psi)) / (be - a))
        # the gait itself (2026-11-26: a vector that matched the lean while the sim stopped stepping scored well without these)
        F[f"rate|{i}|{p}|steps"] = float(sum(np.sum(np.diff(up[k, f].astype(int)) == 1) for f in range(2)) / (be - a))    # steps per second
        F[f"lift|{i}|{p}|p90"] = float(100.0 * np.percentile(z[k].max(axis=1), 90))                                        # foot lift, cm
        if be < b1:
            continue                                                     # the block ended in an excluded window: its stop is not the robot's own
        nxt = min([m[1] for m in moving if m[1] >= b1 - 1e-9] or [np.inf])
        s1 = min(b1 + 4.0, nxt, t_end)
        ks = (t >= b1) & (t < s1)
        if s1 - b1 >= 2.0 and ks.sum() >= 50:
            F[f"stops|{i}|{p}|steps"] = float(sum(np.sum(np.diff(up[ks, f].astype(int)) == 1) for f in range(2)))
            rs = np.convolve(roll[ks], np.ones(25) / 25.0, mode="valid")           # 0.5 s mean: the slow swing, not the step ripple
            F[f"rock|{i}|{p}|roll"] = float(rs.max() - rs.min())                  # how far the roll swings while it settles (deg)
    # where it comes to rest (2026-11-26 day): the robot stands up to 4 deg away from its usual stand after a stop and the fitted sim
    # always returned to the same place. The spread of the resting tilt over the run's stands measures exactly that, whatever the side.
    if len(rest) >= 3:
        F["rest|0|run|roll_sd"], F["rest|0|run|pitch_sd"] = (float(v) for v in np.std(np.array(rest), axis=0))
    for s in range(1, int(math.floor(t_end)) + 1):
        k = (t > s - 1.0) & (t <= s)
        if k.sum() >= 10 and not any(xa < s and xb > s - 1.0 for xa, xb in excl):
            ph = ra.cmd_at(segs, s - 0.5)[3]
            F[f"trace|{s}|{'stand' if ph in ('stand', 'balance') else 'move'}|roll"] = float(roll[k].mean())
            F[f"trace|{s}|{'stand' if ph in ('stand', 'balance') else 'move'}|pitch"] = float(pitch[k].mean())
    return F


def robot_features(run, force=False):
    """the robot side of a run (cached): the bag's IMU + reported joints + leg odometry at 50 Hz, up to 4 s after the last command"""
    f = os.path.join(OUT, f"robot_{run}.json")
    if os.path.exists(f) and not force:
        return json.load(open(f))
    import bag_read as br
    import replay_robot as rr
    R = rr.load_robot(os.path.join(BAGS, "bag_" + RUNS[run][0]))
    t, Q, _ = rr.robot_state(R, "legodo", hz=50.0)
    imu = rr.qmul(Q[:, 3:7], rr.qz(Q[:, 19]))                           # pelvis -> torso IMU: R_imu = R_pelvis Rz(q_torso)
    segs = R["plan"]["segments"]
    t_cmd_end = max(s["t0"] + s["dur"] for s in segs if s["vx"] or s["vy"] or s["wz"])
    roll, pitch = br.lean_of(imu)
    fall = t[(t > 0) & ((np.abs(roll) > 15.0) | (np.abs(pitch) > 15.0))]
    t_end = float(min(t_cmd_end + 4.0, R["plan"]["duration"], t[-1] - 0.1, (fall[0] - 1.0) if len(fall) else np.inf))
    out = {"run": run, "stamp": RUNS[run][0], "walk": R["plan"]["walk"], "t_end": t_end, "t_fall": float(fall[0]) if len(fall) else None,
           "cap": cap_of(run), "F": features(t, Q, imu, Q, segs, t_end, EXCL.get(run, ()))}
    os.makedirs(OUT, exist_ok=True)
    json.dump(out, open(f, "w"))
    return out


def has_bag(run):
    return os.path.isdir(os.path.join(BAGS, "bag_" + RUNS[run][0]))


# ── the TAB-LOG robot side (2026-11-30): a run whose bag is not on this PC (pc4 off) still has its MovementModule tab log, whose
# 1 Hz "LEAN pitch .. roll .." lines are the IMU's instantaneous attitude (main.py: the LEAN formula on the torso IMU, no filter).
# What that allows, scored with the SAME scales / weights / cap as the bag score (so J_tab and J speak one unit):
#     tilt   per block: the mean of the robot's samples in the block   vs the sim's mean over the block (50 Hz)
#     sway   per block: the std of the samples at the robot's instants vs the sim's at the SAME instants (like for like: 4-10 samples)
#     rest   the spread of the resting tilt over the stands (from tilt)
#     trace  per robot sample t_i: the sample itself                    vs the sim's mean over (t_i - 1, t_i]  (replay_gap's pairing)
# What it does NOT have (bag only): drift (odometry), posture (joints), stops and gait (foot FK). J_tab is therefore NOT J: on the
# bag runs both are computed (eval --tab-too) to show how far the two agree.
def robot_tab(run):
    """the robot's LEAN samples on the replay clock (t = 0 at the POLICY SWITCH line), balance stand included -> dict"""
    import re
    import replay_align as ra
    plan = json.load(open(plan_of(run)))
    rx = re.compile(r"^(\d\d):(\d\d):(\d\d)\.(\d+) ")
    S = []
    for line in open(plan["log"], errors="replace"):
        m, l = rx.match(line), ra.LEAN.search(line)
        if m and l:
            tt = int(m.group(1)) * 3600 + int(m.group(2)) * 60 + int(m.group(3)) + float("0." + m.group(4)) - plan["t_switch"]
            S.append((tt, float(l.group(2)), float(l.group(1))))                 # t, roll, pitch (deg, as the robot reports)
    S = np.array(S)
    segs = plan["segments"]
    t_cmd_end = max(s["t0"] + s["dur"] for s in segs if s["vx"] or s["vy"] or s["wz"])
    t_end = float(min(t_cmd_end + 4.0, plan["duration"], S[-1, 0]))
    return {"t": S[:, 0], "roll": S[:, 1], "pitch": S[:, 2], "segs": segs, "t_end": t_end}


def tab_features(t, roll, pitch, ti, segs, t_end, robot, excl=()):
    """the tab-log statistics (see above) of one side. (t, roll, pitch) = that side's series (robot: its LEAN samples; sim: 50 Hz),
    ti = the ROBOT's sample instants (both sides are read at them), robot = True for the robot side (its trace value is the sample)."""
    import replay_align as ra
    F, rest = {}, []
    blocks = [["balance", -6.0, -0.5, None]] + ra.blocks_of(segs)
    at = lambda v, x: np.interp(x, t, v)
    for i, (p, b0, b1, _) in enumerate(blocks):
        if b1 > t_end + 1e-6:
            break
        still = p in ("balance", "stand")
        a = b0 if p == "balance" else (b0 + 2.5 if still else b0 + 0.5)
        be = b1 if still else min([xa for xa, _ in excl if b0 < xa < b1] or [b1])
        if be - a < (1.5 if still else 1.0):
            continue
        tk = ti[(ti >= a) & (ti < be)]                                     # the robot's samples in the block decide the keys
        if len(tk) < 2:
            continue
        k = (t >= a) & (t < be)
        F[f"tilt|{i}|{p}|roll"], F[f"tilt|{i}|{p}|pitch"] = float(roll[k].mean()), float(pitch[k].mean())
        if len(tk) >= 4:
            F[f"sway|{i}|{p}|roll"], F[f"sway|{i}|{p}|pitch"] = float(np.std(at(roll, tk))), float(np.std(at(pitch, tk)))
        if p == "stand":
            rest.append((F[f"tilt|{i}|{p}|roll"], F[f"tilt|{i}|{p}|pitch"]))
    if len(rest) >= 3:
        F["rest|0|run|roll_sd"], F["rest|0|run|pitch_sd"] = (float(v) for v in np.std(np.array(rest), axis=0))
    for j, s in enumerate(ti):
        if s < 1.0 or s > t_end or any(xa < s and xb > s - 1.0 for xa, xb in excl):
            continue
        if robot:
            vr, vp = float(np.interp(s, t, roll)), float(np.interp(s, t, pitch))
        else:
            k = (t > s - 1.0) & (t <= s)
            if k.sum() < 10:
                continue
            vr, vp = float(roll[k].mean()), float(pitch[k].mean())
        ph = "stand" if ra.cmd_at(segs, s - 0.5)[3] in ("stand", "balance") else "move"
        F[f"trace|{j}|{ph}|roll"], F[f"trace|{j}|{ph}|pitch"] = vr, vp
    return F


def robot_tab_features(run):
    R = robot_tab(run)
    return {"run": run, "stamp": RUNS[run][0], "mode": "tab", "t_end": R["t_end"], "t_fall": None, "cap": cap_of(run), "ti": R["t"].tolist(),
            "F": tab_features(R["t"], R["roll"], R["pitch"], R["t"], R["segs"], R["t_end"], True, EXCL.get(run, ()))}


def sim_lean(d, p):
    """a replay dir -> (t, Q_true, Q_reported, imu quat, roll, pitch, t_fall, segments, info): the recorded TRUE state and what the
    robot would report (encoder offsets, the IMU's mount)"""
    import bag_read as br
    import replay_align as ra
    import replay_robot as rr
    rep = ra.load_replay(d)
    t, A, info = ra.load_state(rep)
    Qt = A[:, :34]
    Qr = Qt.copy()
    Qr[:, 7:34] += enc_vec(p)[None]
    mount = rr.qmul(quat_x(p.get("imu_roll", 0.0))[None], quat_y(p.get("imu_pitch", 0.0))[None])
    imu = rr.qmul(rr.qmul(Qt[:, 3:7], rr.qz(Qt[:, 19])), np.repeat(mount, len(Qt), axis=0))
    roll, pitch = br.lean_of(imu)
    down = t[(t > -6.0) & ((np.abs(roll) > 20.0) | (np.abs(pitch) > 20.0) | (Qt[:, 2] < 0.55))]
    t_fall = float(down[0]) if len(down) else None
    return t, Qt, Qr, imu, roll, pitch, t_fall, rep["plan"]["segments"], info


def sim_features(d, p, t_end, excl=()):
    """the sim side of a replay dir, the bag score's statistics"""
    t, Qt, Qr, imu, roll, pitch, t_fall, segs, info = sim_lean(d, p)
    te = min(t_end, t[-1] - 0.05, (t_fall - 0.5) if t_fall is not None else np.inf)
    return features(t, Qr, imu, Qt, segs, te, excl), t_fall, info


def sim_tab_features(d, p, Rb, excl=()):
    """the sim side of a replay dir, the tab score's statistics read at the robot's LEAN instants Rb["ti"]"""
    t, Qt, Qr, imu, roll, pitch, t_fall, segs, info = sim_lean(d, p)
    te = min(Rb["t_end"], t[-1] - 0.05, (t_fall - 0.5) if t_fall is not None else np.inf)
    return tab_features(t, roll, pitch, np.asarray(Rb["ti"]), segs, te, False, excl), t_fall, info


def distance(Fr, Fs):
    """J_run and its parts; a robot entry the sim does not have (it fell, or the replay died) costs the cap"""
    G = {}
    for k, v in Fr.items():
        g = k.split("|")[0]
        e2 = CAP_E2 if k not in Fs else min(((Fs[k] - v) / SCALE[g]) ** 2, CAP_E2)
        G.setdefault(GROUP.get(g, g), []).append(e2)
    parts = {g: float(np.mean(v)) for g, v in G.items()}
    J = sum(WEIGHT[g] * parts[g] for g in parts) / sum(WEIGHT[g] for g in parts)
    return float(J), parts


def readouts(Fr, Fs):
    """Pearson r + rmse of the 1 s roll / pitch trace over the moving seconds; the lean into the sideways step; steps after a stop"""
    o = {}
    for ax in ("roll", "pitch"):
        ks = [k for k in Fr if k.startswith("trace|") and k.endswith("|move|" + ax) and k in Fs]
        if len(ks) >= 5:
            a, b = np.array([Fr[k] for k in ks]), np.array([Fs[k] for k in ks])
            o[f"r_{ax}"] = float(np.corrcoef(a, b)[0, 1]) if a.std() > 0 and b.std() > 0 else float("nan")
            o[f"rmse_{ax}"] = float(np.sqrt(np.mean((a - b) ** 2)))
            o[f"n_{ax}"] = len(ks)
    for nm, F in (("robot", Fr), ("sim", Fs)):
        m = lambda side: np.mean([v for k, v in F.items() if k.startswith("tilt|") and k.endswith(f"|{side}|roll") and k in Fr and k in Fs] or [np.nan])
        o[f"lean_{nm}"] = float(0.5 * (m("right") - m("left")))
        st = [v for k, v in F.items() if k.startswith("stops|") and k in Fr and k in Fs]
        o[f"steps_{nm}"] = [float(np.median(st)), float(max(st))] if st else None
        for q in ("rate", "lift", "rock", "rest"):
            vv = [v for k, v in F.items() if k.startswith(q + "|") and k in Fr and k in Fs]
            o[f"{q}_{nm}"] = float(np.mean(vv)) if vv else None
        bal = [v for k, v in F.items() if k.startswith("tilt|0|balance|")]
        o[f"bal_{nm}"] = bal
        # 2026-11-30: the mean roll per walking phase relative to the balance stand (+ = right side down): "leans right / left"
        b0 = F.get("tilt|0|balance|roll")
        if b0 is not None and "tilt|0|balance|roll" in Fr and "tilt|0|balance|roll" in Fs:
            side = {}
            for ph in ("fwd", "back", "left", "right", "turnL", "turnR", "stand"):
                vv = [v - b0 for k, v in F.items() if k.startswith("tilt|") and k.endswith(f"|{ph}|roll") and k in Fr and k in Fs]
                if vv:
                    side[ph] = float(np.mean(vv))
            mv = [v - b0 for k, v in F.items() if k.startswith("tilt|") and k.endswith("|roll") and k.split("|")[2] not in ("balance", "stand")
                  and k in Fr and k in Fs]
            side["moving"] = float(np.mean(mv)) if mv else None
            o[f"side_{nm}"] = side
    return o


# ── a parameter vector -> the rig ────────────────────────────────────────────────────────────────────────────────────────────────
def rig_args(p, vtag, cap, fx=1.0):
    """-> (plant_variant.py arguments, replay_run.sh arguments); p = None is the exam's own plant. fx multiplies the flex and the
    play (the margin replays: the same plant with 30 % more of what tips it over)"""
    if p is None:
        return None, ["--cap", f"{cap:g}", "--gear", "0,0,0"]
    p = full(p)
    r = math.sqrt(p["lr_ratio"])
    fric = []
    for side, f in (("left", r), ("right", 1.0 / r)):
        for j, g in (("hip_yaw", "fric_hy"), ("hip_pitch", "fric_hp"), ("hip_roll", "fric_hr"), ("knee", "fric_knee"),
                     ("ankle_pitch", "fric_ankle"), ("ankle_roll", "fric_ankle")):
            fric.append(f"{side}_{j}={max(p[g] * f, 0.0):.4f}")
    pv = [vtag, "--fric", ",".join(fric), "--damp", f"legs={p['damp_scale']:.4f}", "--armature-scale", f"legs={p['arm_scale']:.4f}",
          f"--torso-com={p['com_x']:.5f},{p['com_y']:.5f}", "--foot-mu", f"{p['foot_mu']:.4f}", "--contact-tc", f"{p['contact_tc']:.5f}", "--contact-dr", f"{p['contact_dr']:.4f}",
          f"--imu-rp={p['imu_roll']:.6f},{p['imu_pitch']:.6f}"]
    if p["mass_leg"] != 1.0 or p["mass_torso"] != 1.0:
        pv += ["--mass", f"legs={p['mass_leg']:.5f},torso={p['mass_torso']:.5f}"]
    gear = [p["loss_hip"] * r, p["loss_ka"] * r, p["loss_ka"] * r, p["loss_hip"] / r, p["loss_ka"] / r, p["loss_ka"] / r]
    rr_ = ["--delay", str(int(math.floor(p["delay_ms"] / 2.0 + 0.5))), "--cap", f"{cap:g}", "--gear", ",".join(f"{max(g, 0.0):.4f}" for g in gear),
           "--enc", " ".join(f"{o:.5f}" for o in enc_vec(p))]
    if p["stic_hip"] > 0 or p["stic_ka"] > 0:
        rr_ += ["--stiction", ",".join(f"{max(v, 0.0):.4f}" for v in (p["stic_hip"], p["stic_ka"], p["stic_ka"]))]
    flex = [(i, p[k] * fx) for k, ii in (("flex_ap", (4, 10)), ("flex_ar", (5, 11)), ("flex_hr", (2, 8))) for i in ii if p[k] > 0]
    if flex:
        rr_ += ["--flex", ",".join(f"{i}:{k:.6f}" for i, k in flex)]
    play = [(i, p[k] * fx) for k, ii in (("play_ap", (4, 10)), ("play_ar", (5, 11)), ("play_hr", (2, 8))) for i in ii if p[k] > 0]
    if play:
        rr_ += ["--play", ",".join(f"{i}:{k:.6f}" for i, k in play)]
    if any(p[k] != 1.0 for k in ("gain_hip", "gain_knee", "gain_ankle")):
        rr_ += ["--gain", ",".join(f"{p[k]:.4f}" for k in ("gain_hip", "gain_knee", "gain_ankle"))]
    return pv, rr_


class Rigs:
    """the replay instances: one launch every GAP_S at most, none while an exam runs"""

    def __init__(self, slots=SLOTS):
        self.free, self.last, self.lock = list(slots), 0.0, threading.Lock()
        self.waited_exam = 0.0

    @staticmethod
    def exam_running():
        return subprocess.run(["pgrep", "-f", "[t]ools/exam[.]sh"], capture_output=True).returncode == 0

    def reserve(self, n):
        """n instances for one trial, taken TOGETHER (trials that each hold a few and wait for the rest would lock each other out)"""
        while True:
            with self.lock:
                if len(self.free) >= n:
                    got, self.free = self.free[:n], self.free[n:]
                    return got
            time.sleep(1.0)

    def launch_turn(self):
        """wait for this launch's turn: GAP_S after the last one, and no exam running"""
        while True:
            with self.lock:
                if time.time() - self.last >= GAP_S:
                    if self.exam_running():
                        self.waited_exam += 5.0
                    else:
                        self.last = time.time()
                        return
            time.sleep(1.0 if not self.exam_running() else 5.0)

    def release(self, k):
        with self.lock:
            self.free.append(k)


MARGIN_PEN = 1.5      # J points for a vector whose margin replays ALL fall (per failed replay: MARGIN_PEN / their number)
TAB_TOO = False       # eval --tab-too: a bag run also gets its tab-log score J_tab (the check of the tab score against the bag score)


def dropped_frames(d):
    """dropped lock-step frames of a replay (replay_run.sh copies the stack log): such a replay is not bit-identical -> rerun it"""
    f = os.path.join(d, "stack.log")
    return sum(1 for l in open(f, errors="replace") if "no MovementModule command for policy frame" in l) if os.path.exists(f) else 0


def score_dir(run, d, p):
    """one replay dir of a robot run scored against the robot: the bag score when the run's bag is on this PC, else the tab-log
    score (J = J_tab then; "mode" says which). Pure reading: a kept replay dir can be scored again later (rescore), e.g. once the
    bag has been copied off pc4."""
    bag = has_bag(run)
    Rb = robot_features(run) if bag else robot_tab_features(run)
    o = {"mode": "bag" if bag else "tab"}
    try:
        dropped = dropped_frames(d)
        if dropped:
            o["dropped_frames"] = dropped                    # a dropped lock-step frame: the replay is not the plant's own
        if bag:
            Fs, t_fall, info = sim_features(d, p or {}, Rb["t_end"], EXCL.get(run, ()))
        else:
            Fs, t_fall, info = sim_tab_features(d, p or {}, Rb, EXCL.get(run, ()))
        o["J"], o["parts"] = distance(Rb["F"], Fs)
        o["_Fs"] = Fs
        o["sim_fall"], o["seq_gaps"] = t_fall, info["seq_gaps"]
        o.update(readouts(Rb["F"], Fs))
        if bag and TAB_TOO:                              # the tab-log score of a bag run: how far J_tab agrees with J
            Rt = robot_tab_features(run)
            Ft, _, _ = sim_tab_features(d, p or {}, Rt, EXCL.get(run, ()))
            o["J_tab"], o["parts_tab"] = distance(Rt["F"], Ft)
            o["tab"] = {kk: v for kk, v in readouts(Rt["F"], Ft).items() if kk.startswith(("r_", "rmse_", "n_", "side_", "lean_"))}
    except Exception as e:                               # a replay that died: the cap on everything
        o["J"], o["parts"], o["error"] = CAP_E2, {}, repr(e)[:200]
    return o


def evaluate(p, tag, runs, rigs, keep=False, log=None, margin=None):
    """one trial: the scene variant, one replay per run (in parallel on free rigs), the features, J. -> dict
    margin = (runs, fx): after a clean nominal pass, those runs are replayed with flex and play x fx; a fall or a replay that never
    engages there adds MARGIN_PEN / len(runs) to J (res["J_nom"] keeps the nominal score)."""
    vtag = "cl" + "".join(c for c in tag if c.isalnum())
    scene = None
    if p is not None:
        pv, _ = rig_args(p, vtag, 1.0)
        scene = subprocess.run([sys.executable, os.path.join(HERE, "plant_variant.py")] + pv, capture_output=True, text=True, check=True).stdout.split()[0]
    procs = []
    slots = rigs.reserve(len(runs))
    for run, k in zip(runs, slots):
        rigs.launch_turn()
        _, ra_ = rig_args(p, vtag, cap_of(run))
        rtag = f"cl_{tag}_{run}"
        d = os.path.join(LR, rtag)
        shutil.rmtree(d, ignore_errors=True)
        cmd = ["bash", os.path.join(HERE, "replay_run.sh"), plan_of(run)] + (["--scene", scene] if scene else []) + ra_ \
            + (["--walk", RUNS[run][1]] if RUNS[run][1] else []) + ["--tag", rtag, "--record", "--instance", str(k)]
        lf = open(os.path.join(OUT, "launch", f"{rtag}.log"), "w")
        procs.append((run, k, d, subprocess.Popen(cmd, stdout=lf, stderr=subprocess.STDOUT, cwd=ROOT), time.time()))
    res = {"tag": tag, "runs": {}, "J": None}
    for run, k, d, pr, w0 in procs:
        rc = pr.wait()
        rigs.release(k)
        o = {"rc": rc, "wall": time.time() - w0, "instance": k}
        o.update(score_dir(run, d, p))
        res["runs"][run] = o
        if not keep:
            shutil.rmtree(d, ignore_errors=True)
    res["J_nom"] = float(np.mean([o["J"] for o in res["runs"].values()]))
    clean = all("error" not in o and o.get("sim_fall") is None for o in res["runs"].values())
    if margin and p is not None and clean:
        mruns, fx = margin
        mp = []
        for run, k in zip(mruns, rigs.reserve(len(mruns))):
            rigs.launch_turn()
            _, ra_ = rig_args(p, vtag, cap_of(run), fx)
            rtag = f"cl_{tag}m_{run}"
            d = os.path.join(LR, rtag)
            shutil.rmtree(d, ignore_errors=True)
            cmd = ["bash", os.path.join(HERE, "replay_run.sh"), plan_of(run)] + ["--scene", scene] + ra_ \
                + (["--walk", RUNS[run][1]] if RUNS[run][1] else []) + ["--tag", rtag, "--record", "--instance", str(k)]
            lf = open(os.path.join(OUT, "launch", f"{rtag}.log"), "w")
            mp.append((run, k, d, subprocess.Popen(cmd, stdout=lf, stderr=subprocess.STDOUT, cwd=ROOT)))
        res["margin"] = {}
        for run, k, d, pr in mp:
            pr.wait()
            rigs.release(k)
            try:
                _, t_fall, _ = sim_features(d, p, robot_features(run)["t_end"])
                res["margin"][run] = "ok" if t_fall is None else f"fall {t_fall:.0f}s"
            except Exception as e:
                res["margin"][run] = "dead " + repr(e)[:60]
            if not keep:
                shutil.rmtree(d, ignore_errors=True)
        res["margin_fail"] = sum(v != "ok" for v in res["margin"].values())
    if scene and not keep:
        for f in (scene, scene.replace("scene_", "h1_2_").replace("_desk.xml", ".xml")):
            try:
                os.remove(os.path.join(H12, f))
            except OSError:
                pass
    res["J"] = res["J_nom"] + (MARGIN_PEN * res["margin_fail"] / len(margin[0]) if res.get("margin_fail") else 0.0)
    return res


def line_of(res):
    out = []
    for run, o in res["runs"].items():
        if "error" in o:
            out.append(f"{run} FAILED {o['error'][:60]}")
            continue
        st = o.get("steps_sim"), o.get("steps_robot")
        out.append(f"{run} J {o['J']:.2f} r {o.get('r_roll', float('nan')):+.2f} rmse {o.get('rmse_roll', float('nan')):.2f} lean {o['lean_sim']:+.2f}/{o['lean_robot']:+.2f}"
                   f" steps {st[0]}/{st[1]}" + (f" FALL {o['sim_fall']:.0f}s" if o["sim_fall"] is not None else ""))
    mg = f" (nominal {res['J_nom']:.3f}; margin {res['margin']})" if res.get("margin") is not None else ""
    return f"J {res['J']:.3f}{mg} | " + " | ".join(out)


def orphan_check(slots=SLOTS):
    """a state recorder left on one of OUR instances' DDS domains (1 + instance) would write into this run's replays"""
    import re
    r = subprocess.run(["pgrep", "-af", "[s]im_state_recorder"], capture_output=True, text=True).stdout.strip()
    r = "\n".join(l for l in r.splitlines() if (m := re.search(r"--domain (\d+)", l)) and int(m.group(1)) - 1 in slots)
    if r:
        sys.exit("state recorders are still running (they would write into this run's replays):\n" + r)


def load_params(spec):
    if spec == "stock":
        return None
    if spec == "v1mot":
        return dict(V1MOT)
    if spec == "stockvec":
        return dict(STOCK)
    J = json.load(open(spec))
    return full({**V1MOT, **(J["best"]["params"] if "best" in J else J.get("params", J))})


def robot_cmd(a):
    for run in (a.runs.split(",") if a.runs else RUNS):
        R = robot_features(run, force=a.force)
        n = {}
        for k in R["F"]:
            n[k.split("|")[0]] = n.get(k.split("|")[0], 0) + 1
        print(f"{run}: {R['walk']} cap {R['cap']:g} t_end {R['t_end']:.1f} s fall {R['t_fall']} | entries {n} | balance roll / pitch "
              f"{R['F'].get('tilt|0|balance|roll', float('nan')):+.2f} / {R['F'].get('tilt|0|balance|pitch', float('nan')):+.2f}")


def eval_cmd(a):
    os.makedirs(os.path.join(OUT, "launch"), exist_ok=True)
    global GAP_S, TAB_TOO
    GAP_S, TAB_TOO = a.gap, a.tab_too
    lo, hi = (int(v) for v in a.slots.split("-"))
    orphan_check(range(lo, hi + 1))
    rigs = Rigs(tuple(range(lo, hi + 1)))
    P = [(s, load_params(s)) for s in a.params.split(",")]
    with cf.ThreadPoolExecutor(len(P)) as ex:
        mg = (a.margin_runs.split(","), a.margin_x) if a.margin_runs else None
        futs = {ex.submit(evaluate, p, f"{a.tag}{i}", a.runs.split(","), rigs, a.keep, None, mg): s for i, (s, p) in enumerate(P)}
        for f in cf.as_completed(futs):
            res = f.result()
            res["params_spec"] = futs[f]
            for o in res["runs"].values():
                o.pop("_Fs", None)
            json.dump(res, open(os.path.join(OUT, f"eval_{res['tag']}.json"), "w"), indent=1)
            print(f"[{futs[f]}] {line_of(res)}", flush=True)
            for run, o in res["runs"].items():
                print(f"    {run} [{o.get('mode')}]: parts {json.dumps({k: round(v, 2) for k, v in o.get('parts', {}).items()})} r_pitch {o.get('r_pitch')} bal sim {o.get('bal_sim')} robot {o.get('bal_robot')} wall {o['wall']:.0f} s"
                      + (f" | J_tab {o['J_tab']:.3f} r_tab {o['tab'].get('r_roll', float('nan')):+.2f} / {o['tab'].get('r_pitch', float('nan')):+.2f}" if "J_tab" in o else "")
                      + (f" | DROPPED FRAMES {o['dropped_frames']}" if o.get("dropped_frames") else ""))


def rescore_cmd(a):
    """score KEPT replay dirs again (no rig launched): logs/replay/cl_<tag><i>_<run> of an earlier `eval --keep`, the i-th --params.
    The robot side is re-read: once a run's bag is in ~/robot_bags the bag score replaces the tab-log score (delete the cached
    logs/plant_fit_cl/robot_<run>.json first if one exists). Identical parameters replay bit for bit, so this equals a re-run."""
    global TAB_TOO
    TAB_TOO = a.tab_too
    for i, spec in enumerate(a.params.split(",")):
        p = load_params(spec)
        res = {"tag": f"{a.tag}{i}", "runs": {}, "params_spec": spec, "rescored": time.strftime("%F %T")}
        for run in a.runs.split(","):
            o = score_dir(run, os.path.join(LR, f"cl_{a.tag}{i}_{run}"), p)
            o.pop("_Fs", None)
            res["runs"][run] = o
        res["J"] = res["J_nom"] = float(np.mean([o["J"] for o in res["runs"].values()]))
        json.dump(res, open(os.path.join(OUT, f"eval_{a.tag}{i}_rescore.json"), "w"), indent=1)
        print(f"[{spec}] {line_of(res)}  ({', '.join(r + ' ' + o['mode'] for r, o in res['runs'].items())})", flush=True)


def search_cmd(a):
    import optuna
    optuna.logging.set_verbosity(optuna.logging.WARNING)
    lo, hi = (int(v) for v in a.slots.split("-"))
    orphan_check(range(lo, hi + 1))
    os.makedirs(os.path.join(OUT, "launch"), exist_ok=True)
    runs = a.runs.split(",")
    for r in runs:
        robot_features(r)
    base = full(load_params(a.base))
    free = [k for k in (a.free.split(",") if a.free else SPACE) if k not in a.fix.split(",")]
    if "fric_hip" in free:                                              # the old single hip friction moves all three it is not split into
        for k in HIPF:
            if k not in free:
                base.pop(k)
    margin = (a.margin_runs.split(","), a.margin_x) if a.margin_runs else None
    dists = {k: optuna.distributions.FloatDistribution(*SPACE[k]) for k in free}
    x0 = {k: float(np.clip(base[k], *SPACE[k])) for k in free}
    db = os.path.join(OUT, f"study_{a.tag}.db")
    sampler = optuna.samplers.CmaEsSampler(seed=a.seed, popsize=a.pop, x0=x0, sigma0=a.sigma0)
    study = optuna.create_study(study_name=a.tag, storage=f"sqlite:///{db}", sampler=sampler, direction="minimize", load_if_exists=True)
    if not study.trials:
        study.enqueue_trial(x0)
        for f in filter(None, a.seeds.split(",")):
            q = full(load_params(f))
            study.enqueue_trial({k: float(np.clip(q[k], *SPACE[k])) for k in free})
    hh, mm = (int(v) for v in a.until.split(":"))
    now = time.localtime()
    dl = time.mktime(now[:3] + (hh, mm, 0) + now[6:])
    if dl < time.time():
        dl += 86400.0
    global GAP_S
    GAP_S = a.gap
    lo, hi = (int(v) for v in a.slots.split("-"))
    rigs = Rigs(tuple(range(lo, hi + 1)))
    logf = open(os.path.join(OUT, f"search_{a.tag}.log"), "a")
    def say(s):
        print(s, flush=True); logf.write(s + "\n"); logf.flush()
    say(f"## {time.strftime('%F %T')} search {a.tag}: runs {runs}, {len(free)} free parameters, base {a.base}, pop {a.pop}, sigma0 {a.sigma0}, {a.par} trials in parallel, until {a.until}")
    best = min((t.value for t in study.trials if t.value is not None), default=np.inf)
    pending = {}
    with cf.ThreadPoolExecutor(a.par) as ex:
        while True:
            while len(pending) < a.par and time.time() < dl and len(study.trials) < a.trials and not os.path.exists(os.path.join(OUT, f"STOP_{a.tag}")):
                t = study.ask(dists)
                p = {**base, **t.params}
                pending[ex.submit(evaluate, p, f"{a.tag}t{t.number}", runs, rigs, False, None, margin)] = (t, p)
            if not pending:
                break
            done, _ = cf.wait(list(pending), return_when=cf.FIRST_COMPLETED)
            for f in done:
                t, p = pending.pop(f)
                try:
                    res = f.result()
                except Exception as e:
                    say(f"trial {t.number} crashed: {e!r}")
                    study.tell(t, state=optuna.trial.TrialState.FAIL)
                    continue
                for o in res["runs"].values():
                    o.pop("_Fs", None)
                t.set_user_attr("runs", res["runs"])
                t.set_user_attr("J_nom", res["J_nom"]); t.set_user_attr("margin", res.get("margin"))
                study.tell(t, res["J"])
                star = ""
                if res["J"] < best:
                    best, star = res["J"], "  <-- best"
                    json.dump({"tag": a.tag, "trial": t.number, "J": res["J"], "best": {"params": p}, "runs": res["runs"]},
                              open(os.path.join(OUT, f"best_{a.tag}.json"), "w"), indent=1)
                say(f"{time.strftime('%T')} t{t.number} {line_of(res)}{star}")
    say(f"## {time.strftime('%F %T')} search {a.tag} ended: {len(study.trials)} trials, best J {best:.4f}, waited for exams ~{rigs.waited_exam:.0f} s")


# ── the Gauss-Newton track: the score is a sum of squares, so use the residuals themselves ───────────────────────────────────────
LM_GROUPS = ("tilt", "sway", "drift", "yawrate", "posture", "trace", "stops", "rock", "rate", "lift")     # the step is computed from these (steps after a stop are counts)


def residuals(res, runs, keys=None):
    """the trial's residual vector r with J ~= sum(r^2): per run and group, sqrt(w_g / (n_g W R)) * clip((sim - robot) / s_g, -4, 4);
    keys = [(run, key)] fixes the entries (a missing sim entry = the cap). -> r[n], keys"""
    Wsum = sum(WEIGHT.values())
    if keys is None:
        keys = [(run, k) for run in runs for k in robot_features(run)["F"] if k.split("|")[0] in LM_GROUPS]
    n = {}
    for run, k in keys:
        g = k.split("|")[0]
        g = GROUP.get(g, g)
        n[(run, g)] = n.get((run, g), 0) + 1
    r = np.empty(len(keys))
    for i, (run, k) in enumerate(keys):
        g0 = k.split("|")[0]
        g = GROUP.get(g0, g0)
        Fs = res["runs"][run].get("_Fs") or {}
        e = 4.0 if k not in Fs else float(np.clip((Fs[k] - robot_features(run)["F"][k]) / SCALE[g0], -4.0, 4.0))
        r[i] = math.sqrt(WEIGHT[g] / (n[(run, g)] * Wsum * len(runs))) * e
    return r, keys


def lm_cmd(a):
    """Levenberg-Marquardt on the residual vector, the Jacobian by one-sided finite differences on the rigs:
        (J^T J + lam diag(J^T J)) du = -J^T r         u = the parameters in units of their range
    per iteration: one replay set per free parameter (the Jacobian) + one per damping value lam (the candidates); the best candidate
    is accepted if its J is lower, else the damping grows. Worked: 23 parameters + 5 candidates = 28 trials an iteration."""
    lo_, hi_ = (int(v) for v in a.slots.split("-"))
    global GAP_S
    GAP_S = a.gap
    orphan_check(range(lo_, hi_ + 1))
    os.makedirs(os.path.join(OUT, "launch"), exist_ok=True)
    runs = a.runs.split(",")
    rigs = Rigs(tuple(range(lo_, hi_ + 1)))
    free = [k for k in SPACE if k not in a.fix.split(",")]
    lo = np.array([SPACE[k][0] for k in free]); hi = np.array([SPACE[k][1] for k in free]); rng = hi - lo
    base = load_params(a.start)
    u = np.clip((np.array([base.get(k, STOCK[k]) for k in free]) - lo) / rng, 0.0, 1.0)
    hh, mm = (int(v) for v in a.until.split(":"))
    now = time.localtime()
    dl = time.mktime(now[:3] + (hh, mm, 0) + now[6:])
    if dl < time.time():
        dl += 86400.0
    logf = open(os.path.join(OUT, f"lm_{a.tag}.log"), "a")
    jl = open(os.path.join(OUT, f"lm_{a.tag}.jsonl"), "a")
    def say(s):
        print(s, flush=True); logf.write(s + "\n"); logf.flush()
    cnt = [0]
    def P(uu):
        return {**base, **{k: float(lo[i] + uu[i] * rng[i]) for i, k in enumerate(free)}}
    def run_many(us, what):
        """evaluate the vectors us in parallel (a.par at a time) -> [res]"""
        out = [None] * len(us)
        with cf.ThreadPoolExecutor(a.par) as ex:
            futs = {}
            for i, uu in enumerate(us):
                cnt[0] += 1
                futs[ex.submit(evaluate, P(uu), f"{a.tag}n{cnt[0]}", runs, rigs, False)] = i
            for f in cf.as_completed(futs):
                i = futs[f]
                out[i] = f.result()
                jl.write(json.dumps({"what": what, "i": i, "J": out[i]["J"], "params": P(us[i]),
                                     "runs": {r: {k: v for k, v in o.items() if k != "_Fs"} for r, o in out[i]["runs"].items()}}) + "\n"); jl.flush()
        return out
    say(f"## {time.strftime('%F %T')} lm {a.tag}: runs {runs}, {len(free)} free parameters, start {a.start}, step {a.h} of the range, {a.par} trials in parallel, until {a.until}")
    cur = run_many([u], "start")[0]
    r0, keys = residuals(cur, runs)
    Jc = cur["J"]
    best = Jc
    say(f"{time.strftime('%T')} start {line_of(cur)}")
    json.dump({"tag": a.tag, "J": Jc, "best": {"params": P(u)}}, open(os.path.join(OUT, f"best_{a.tag}.json"), "w"), indent=1)
    lam, h, it = a.lam, a.h, 0
    while time.time() < dl and not os.path.exists(os.path.join(OUT, f"STOP_{a.tag}")):
        it += 1
        sgn = np.where(u + h <= 1.0, 1.0, -1.0)                          # step into the range
        U = [u + np.eye(len(free))[i] * sgn[i] * h for i in range(len(free))]
        R = run_many(U, f"jac{it}")
        Jm = np.stack([(residuals(R[i], runs, keys)[0] - r0) / (sgn[i] * h) for i in range(len(free))], axis=1)
        dJ = [R[i]["J"] - Jc for i in range(len(free))]
        say(f"{time.strftime('%T')} it {it} Jacobian done; the J change of each +-{h:g} step: " + ", ".join(f"{k} {d:+.2f}" for k, d in zip(free, dJ)))
        # a finite-difference point that is itself better than the current one is a free candidate
        A = Jm.T @ Jm
        g = Jm.T @ r0
        cands = []
        for mult in (0.1, 0.5, 2.0, 8.0, 32.0):
            du = np.linalg.solve(A + lam * mult * (np.diag(np.diag(A)) + 1e-9 * np.eye(len(free))), -g)
            m = np.max(np.abs(du))
            if m > a.maxstep:
                du *= a.maxstep / m
            cands.append(np.clip(u + du, 0.0, 1.0))
        C = run_many(cands, f"cand{it}")
        allc = [(C[i]["J"], cands[i], C[i], f"lam x{m}") for i, m in enumerate((0.1, 0.5, 2.0, 8.0, 32.0))] + \
               [(R[i]["J"], U[i], R[i], f"fd {free[i]}") for i in range(len(free))]
        Jn, un, rn, why = min(allc, key=lambda x: x[0])
        say(f"{time.strftime('%T')} it {it} candidates J: " + ", ".join(f"{c[3]} {c[0]:.3f}" for c in allc[:5]) + f" | best single step {min(allc[5:], key=lambda x: x[0])[3]} {min(c[0] for c in allc[5:]):.3f}")
        if Jn < Jc - 0.02:
            u, cur, Jc = un, rn, Jn
            r0 = residuals(cur, runs, keys)[0]
            lam = max(lam * (0.5 if why.startswith("lam") else 1.0), 1e-3)
            say(f"{time.strftime('%T')} it {it} ACCEPT {why}: {line_of(cur)}")
            if Jc < best:
                best = Jc
                json.dump({"tag": a.tag, "J": Jc, "iteration": it, "best": {"params": P(u)}, "runs": {r: {k: v for k, v in o.items() if k != "_Fs"} for r, o in cur["runs"].items()}},
                          open(os.path.join(OUT, f"best_{a.tag}.json"), "w"), indent=1)
        else:
            lam *= 6.0
            h = max(h * 0.7, 0.02)
            say(f"{time.strftime('%T')} it {it} no candidate below {Jc:.3f}: damping -> {lam:g}, step -> {h:g}")
    say(f"## {time.strftime('%F %T')} lm {a.tag} ended after {it} iterations, {cnt[0]} trials: J {best:.4f}")


def scan_cmd(a):
    """single-knob variants of a base vector, side by side: --vars "d5:delay_ms=10;soft:contact_tc=0.04,foot_mu=0.7;..." -> J and its parts"""
    lo, hi = (int(v) for v in a.slots.split("-"))
    global GAP_S
    GAP_S = a.gap
    orphan_check(range(lo, hi + 1))
    os.makedirs(os.path.join(OUT, "launch"), exist_ok=True)
    rigs = Rigs(tuple(range(lo, hi + 1)))
    base = load_params(a.base)
    runs = a.runs.split(",")
    V = []
    for item in filter(None, a.vars.split(";")):
        nm, kv = item.split(":")
        V.append((nm, {**base, **{k: float(v) for k, v in (x.split("=") for x in kv.split(",") if x)}}))
    out = {}
    with cf.ThreadPoolExecutor(a.par) as ex:
        futs = {ex.submit(evaluate, p, f"{a.tag}{nm}", runs, rigs, False): (nm, p) for nm, p in V}
        for f in cf.as_completed(futs):
            nm, p = futs[f]
            res = f.result()
            for o in res["runs"].values():
                o.pop("_Fs", None)
            out[nm] = {"J": res["J"], "params": p, "runs": res["runs"]}
            G = ("tilt", "sway", "drift", "posture", "stops", "trace", "gait", "rest")
            parts = {g: float(np.mean([o["parts"].get(g, CAP_E2) for o in res["runs"].values()])) for g in G}
            st = [o.get("steps_sim") for o in res["runs"].values()]
            print(f"{time.strftime('%T')} {nm:10s} J {res['J']:.3f} | " + " ".join(f"{g} {parts[g]:.2f}" for g in G) + " | steps sim " + " ".join(str(x[0]) + "/" + str(x[1]) if x else "-" for x in st)
                  + " | rate/lift/rock sim " + " ".join(f"{np.mean([o.get(q + '_sim') or 0 for o in res['runs'].values()]):.2f}" for q in ("rate", "lift", "rock"))
                  + " robot " + " ".join(f"{np.mean([o.get(q + '_robot') or 0 for o in res['runs'].values()]):.2f}" for q in ("rate", "lift", "rock"))
                  + " | r " + " ".join(f"{o.get('r_roll', float('nan')):+.2f}" for o in res["runs"].values()) + " | falls " + str(sum(o.get("sim_fall") is not None for o in res["runs"].values())), flush=True)
            json.dump(out, open(os.path.join(OUT, f"scan_{a.tag}.json"), "w"), indent=1)


def show_cmd(a):
    import optuna
    study = optuna.load_study(study_name=a.tag, storage=f"sqlite:///{os.path.join(OUT, f'study_{a.tag}.db')}")
    T = sorted([t for t in study.trials if t.value is not None], key=lambda t: t.value)
    print(f"{a.tag}: {len(T)} finished trials; trial 0 (the start) J {next((t.value for t in T if t.number == 0), None)}")
    for t in T[:a.top]:
        rr_ = t.user_attrs.get("runs", {})
        print(f"t{t.number} J {t.value:.3f} | " + " | ".join(f"{r} {o['J']:.2f} r {o.get('r_roll', float('nan')):+.2f} lean {o.get('lean_sim', float('nan')):+.2f}/{o.get('lean_robot', float('nan')):+.2f}" for r, o in rr_.items()))
    top = T[:max(10, len(T) // 20)]
    print(f"\nparameter | start | best | median of the best {len(top)} (p10 .. p90) | range")
    b = T[0]
    for k in sorted(b.params):
        v = np.array([t.params[k] for t in top])
        x0 = next((t.params[k] for t in study.trials if t.number == 0), float("nan"))
        print(f"{k:10s} | {x0:+.4f} | {b.params[k]:+.4f} | {np.median(v):+.4f} ({np.percentile(v, 10):+.4f} .. {np.percentile(v, 90):+.4f}) | {SPACE[k]}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sp = ap.add_subparsers(dest="cmd", required=True)
    a = sp.add_parser("robot"); a.add_argument("--runs", default=""); a.add_argument("--force", action="store_true")
    a = sp.add_parser("eval"); a.add_argument("--params", default="stock"); a.add_argument("--runs", required=True); a.add_argument("--tag", required=True)
    a.add_argument("--keep", action="store_true"); a.add_argument("--slots", default="40-51"); a.add_argument("--gap", type=float, default=8.0)
    a.add_argument("--margin-runs", default=""); a.add_argument("--margin-x", type=float, default=1.3)
    a.add_argument("--tab-too", action="store_true", help="bag runs: also the tab-log score J_tab (how far it agrees with J)")
    a = sp.add_parser("rescore"); a.add_argument("--params", required=True); a.add_argument("--runs", required=True); a.add_argument("--tag", required=True)
    a.add_argument("--tab-too", action="store_true")
    a = sp.add_parser("search"); a.add_argument("--tag", required=True); a.add_argument("--runs", default="1125a,surg2,cover,t58")
    a.add_argument("--base", default="v1mot"); a.add_argument("--seeds", default=""); a.add_argument("--fix", default=""); a.add_argument("--par", type=int, default=3)
    a.add_argument("--free", default="", help="only these parameters move (default: all of SPACE minus --fix)")
    a.add_argument("--margin-runs", default="", help="runs replayed again with flex and play x --margin-x; a fall there costs J")
    a.add_argument("--margin-x", type=float, default=1.3)
    a.add_argument("--pop", type=int, default=16); a.add_argument("--sigma0", type=float, default=0.12); a.add_argument("--seed", type=int, default=20261126)
    a.add_argument("--until", default="06:15"); a.add_argument("--trials", type=int, default=100000)
    a.add_argument("--slots", default="40-51", help="replay instances, first-last"); a.add_argument("--gap", type=float, default=8.0)
    a = sp.add_parser("show"); a.add_argument("--tag", required=True); a.add_argument("--top", type=int, default=8)
    a = sp.add_parser("scan"); a.add_argument("--tag", required=True); a.add_argument("--base", required=True); a.add_argument("--vars", required=True)
    a.add_argument("--runs", default="1125a,enc02,t28w,t58"); a.add_argument("--par", type=int, default=3); a.add_argument("--slots", default="40-51"); a.add_argument("--gap", type=float, default=8.0)
    a = sp.add_parser("lm"); a.add_argument("--tag", required=True); a.add_argument("--runs", default="1125a,enc02,t28w,t58"); a.add_argument("--start", required=True)
    a.add_argument("--fix", default=""); a.add_argument("--par", type=int, default=2); a.add_argument("--h", type=float, default=0.08)
    a.add_argument("--lam", type=float, default=1.0); a.add_argument("--maxstep", type=float, default=0.25); a.add_argument("--until", default="06:15")
    a.add_argument("--slots", default="52-59"); a.add_argument("--gap", type=float, default=8.0)
    args = ap.parse_args()
    {"robot": robot_cmd, "eval": eval_cmd, "rescore": rescore_cmd, "search": search_cmd, "show": show_cmd, "lm": lm_cmd, "scan": scan_cmd}[args.cmd](args)


if __name__ == "__main__":
    main()
