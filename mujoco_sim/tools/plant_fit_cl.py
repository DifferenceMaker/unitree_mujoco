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
Beside J (unchanged): J2 (2026-11-30 night, WEIGHT2) and, 2026-12-01, the speed-bin side read-out JV and J3 = J2 + JV's group (VBINS,
WEIGHT3): the roll vs the balance stand and the lateral velocity of straight walking, pooled per commanded-speed bin; and per-side
load- / speed-dependent plant terms dflex_* / dloss_* / dstic_* / ddamp_* / dgain_* (STOCK, rig_args; each off at 0).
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
    # 2026-12-01 (s6_seed_cover, cap 1.0; each bag starts ~10 s after its tab folder: bag_of pairs them). 1201home = the first homing
    # that ended READY (DecisionModule commands; its plan replays the walk -> balance switch, replay_plan.py --switch-back 6);
    # 1201att1 = the first homing attempt, its plan cut at 13:39:27.0 (--until: the BridgeModule tab was stopped at 13:39:27.1);
    # 1201tel = a teleop run with the old loop timing (its tab folder names no policy: the rig walk given explicitly)
    "1201home": ("2026-12-01_141038_balance_s6_seed_cover", ""), "1201att1": ("2026-12-01_133538_balance_s6_seed_cover", ""),
    "1201tel": ("2026-12-01_135825_balance", "s6_seed_cover"),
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
         "play_ap": 0.0, "play_ar": 0.0, "play_hr": 0.0, "gain_hip": 1.0, "gain_knee": 1.0, "gain_ankle": 1.0, "mass_leg": 1.0, "mass_torso": 1.0,
         # 2026-11-30 night (structure for the stops and the drift; each OFF at its stock value, so older vectors give the same rig):
         #   sea_ar / sea_ap  a DAMPED series compliance at the ankle roll / pitch motors (tools/r2s_sea_build.sh): k rad/Nm, damper D
         #                    (sea_*_d, Nm s/rad), stop (sea_*_max, rad; 0 = none); the deflection is a state, reported q = true q + delta
         #   flex_hy, play_hy hip-yaw load flex (rad/Nm) / play (rad) through the existing SIM_FLEX / SIM_PLAY paths (motors 0 and 6)
         #   foot_tor         the foot-floor TORSIONAL friction (MuJoCo's second friction number, stock 0.005): foot yaw slip
         #   sole_dmin, sole_w  a SOFT SOLE: the foot-floor contact's solimp = (sole_dmin, 0.95, sole_w, 0.5, 2) instead of MuJoCo's
         #                    (0.9, 0.95, 0.001, 0.5, 2): the contact is soft for the first sole_w of penetration and stiffens after it
         "sea_ar": 0.0, "sea_ar_d": 0.0, "sea_ar_max": 0.0, "sea_ap": 0.0, "sea_ap_d": 0.0, "sea_ap_max": 0.0,
         "flex_hy": 0.0, "play_hy": 0.0, "foot_tor": 0.005, "sole_dmin": 0.0, "sole_w": 0.001,
         # sole_soft: the soft sole as ONE number s in [0, 1] for the search: solimp dmin = 0.9 - 0.6 s, width = 0.001 + 0.004 s
         # (s 0 = MuJoCo's default (0.9, 0.001); 0.33 ~ scan b3 (0.7, 0.002); 1 = scan b2 (0.3, 0.005)); used when sole_dmin is 0
         "sole_soft": 0.0,
         # 2026-12-01 (the speed-dependent side lean): PER-SIDE load- or speed-dependent terms, each OFF at 0 (older vectors give the
         # same rig, byte for byte). One signed number per joint (group); the SIGN picks the leg: + = the LEFT leg, - = the right leg.
         #   dflex_<j>   extra load flex (rad/Nm, the SIM_FLEX path) on ONE leg's joint j (hp, kn, ap, ar, hr; hy added 2026-12-01 after
         #               scan v1: a load-dependent toe-in / toe-out of one foot): reported q = true q + k tau
         #   dloss_<g>   extra gear loss (fraction, SIM_GEAR_LOSS) on ONE leg's group g (hip, knee, ankle): tau_link -= d |tau| tanh(dq/0.05)
         #   dstic_<g>   extra load stiction (fraction, SIM_GEAR_STICTION) on ONE leg's group g: frictionloss += d |tau|
         #   ddamp_<g>   extra viscous damping (Nm s/rad, the scene's joint damping) on ONE leg's group g: tau -= b dq (grows with speed)
         #   dgain_<g>   motor gain ASYMMETRY (SIM_GAIN): gain_L = g (1 + d), gain_R = g (1 - d)   (+ = the left motors stronger)
         # Worked: dflex_kn +0.0005 rad/Nm, a stance knee carrying 80 Nm -> the LEFT knee sits 0.04 rad (2.3 deg) more bent than its
         # encoder says, the right one as before; double the load (faster walking), double the unseen bend.
         **{f"dflex_{j}": 0.0 for j in ("hp", "kn", "ap", "ar", "hr", "hy")},
         **{f"{c}_{g}": 0.0 for c in ("dloss", "dstic", "ddamp", "dgain") for g in ("hip", "knee", "ankle")},
         # deff_<j> (2026-12-01 evening, post hoc: a one-sided TORQUE LIMIT, the only threshold-like term): the actuator force range of
         # ONE leg's joint j (hy, hp, hr, kn, ap, ar) lowered to (1 - |d|) x the model's (hips 200, knee 300, ankle pitch 60 / roll 40 Nm),
         # + = left, - = right. Worked: deff_hr -0.2 -> the right hip roll saturates at 160 Nm, the left at 200.
         **{f"deff_{j}": 0.0 for j in ("hy", "hp", "hr", "kn", "ap", "ar")},
         # ts_<j> / tss_<j> / ts_v (2026-12-01 night): a motor TORQUE-SPEED limit (tools/r2s_ts_build.sh, its own sim copy): the torque falls
         # linearly from the joint's peak (EFF_LIM) at w_k = TS_KNEE w_0 to zero at the no-load speed w_0 (rad/s); ts_<j> = w_0 on ONE leg
         # (+ = left, - = right), tss_<j> = w_0 on both legs, 0 = no limit; ts_v = a factor on every w_0 and w_k (the supply voltage).
         # Worked: ts_ap -12 -> the right ankle pitch gives at most 60 x (12 - 9) / (12 - 6) = 30 Nm at 9 rad/s.
         **{f"{c}_{j}": 0.0 for c in ("ts", "tss") for j in ("hr", "ar", "ap", "kn")}, "ts_v": 1.0}
HIPF =("fric_hy", "fric_hp", "fric_hr")      # the hip friction per joint (2026-11-26 day); absent = fric_hip on all three
# fj_<joint>_<side>, fj_torso (2026-12-07, the gantry identification): a MEASURED Coulomb friction (Nm) of ONE joint on ONE side, e.g.
# fj_kn_r 2.39 = the right knee. > 0 replaces what fric_* and lr_ratio give that joint (lr_ratio then only splits the gear loss);
# 0 = not pinned, the rig as before, byte for byte. The closed-loop search could not tell the joints apart: n3best has knee 0.79 Nm
# (measured 1.97 / 2.39) and hip roll 2.66 (measured 1.55 / 1.69). Worked: fj_ap_l 1.19 at the ankle's kp 40 = a band of
# 1.19 / 40 = 0.030 rad in which the left ankle pitch does not answer.
FJ = [f"fj_{j}_{s}" for s in "lr" for j in LEG] + ["fj_torso"]
STOCK.update({k: 0.0 for k in FJ})
# fimp_ankle (2026-12-07, the gantry identification): the IMPEDANCE of the ankle joints' friction constraint (MuJoCo solimpfriction d).
# MuJoCo's joint friction is soft: below a speed that grows as the joint's inertia shrinks it is a viscous drag, not a hold. With the
# default d 0.9 the ankle (armature 0.011) drags at ~12 Nm s/rad up to ~0.1 rad/s: at the gantry's 0.05 rad/s a 1.19 Nm ankle read
# 0.60 Nm and crept where the robot's stuck; d 0.99 reads 1.04 Nm with the robot's stick band (32.5 vs 31.9 mrad). Knees and hips
# (armature 0.07 .. 0.18) already hold at 0.9. 0 = absent = the rig as before, byte for byte.
STOCK["fimp_ankle"] = 0.0


def full(p):
    """a vector with every key: stock where it says nothing, and the three hip frictions from fric_hip if it does not split them"""
    q = resolve_as({**STOCK, **(p or {})})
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
         **{k: ((-0.10, 0.10) if "_ap_" in k else (-0.06, 0.06)) for k in ENC},
         "sea_ar": (0.0, 0.012), "sea_ar_d": (0.0, 40.0), "sea_ar_max": (0.0, 0.10), "sea_ap": (0.0, 0.006), "sea_ap_d": (0.0, 40.0), "sea_ap_max": (0.0, 0.10),
         "flex_hy": (0.0, 0.004), "play_hy": (0.0, 0.06), "foot_tor": (0.0005, 0.05), "sole_dmin": (0.0, 0.95), "sole_w": (0.0005, 0.01), "sole_soft": (0.0, 1.0),
         # 2026-11-30 night: the encoder pairs as their one-sided part a and mirror-symmetric part s (tools/drift_ablate.py): pitch joints
         # a = (L - R) / 2, s = (L + R) / 2; roll / yaw joints a = (L + R) / 2, s = (L - R) / 2 (see ENC_AS)
         **{f"{c}_{j}": (-0.06, 0.06) for j in ("hy", "hp", "hr", "kn", "ar") for c in ("a", "s")}, "a_ap": (-0.10, 0.10), "s_ap": (-0.10, 0.10),
         # 2026-12-01: the per-side terms (signed: + = left leg, - = right leg; see STOCK)
         "dflex_hp": (-0.002, 0.002), "dflex_kn": (-0.002, 0.002), "dflex_ap": (-0.004, 0.004), "dflex_ar": (-0.008, 0.008), "dflex_hr": (-0.002, 0.002), "dflex_hy": (-0.004, 0.004),
         **{f"deff_{j}": (-0.5, 0.5) for j in ("hy", "hp", "hr", "kn", "ap", "ar")},
         **{f"dloss_{g}": (-0.3, 0.3) for g in ("hip", "knee", "ankle")}, **{f"dstic_{g}": (-0.4, 0.4) for g in ("hip", "knee", "ankle")},
         **{f"ddamp_{g}": (-5.0, 5.0) for g in ("hip", "knee", "ankle")}, **{f"dgain_{g}": (-0.25, 0.25) for g in ("hip", "knee", "ankle")},
         "fimp_ankle": (0.9, 0.995)}

# the (a, s) parametrisation of an encoder pair (2026-11-30 night): a vector may carry a_<j> / s_<j> instead of enc_<j>_l / enc_<j>_r;
# a reflection in the sagittal plane keeps a pitch angle and flips a roll / yaw angle, so the part that biases the robot to ONE side is
#     pitch (hp, kn, ap):  a = (L - R) / 2,  s = (L + R) / 2   ->  L = s + a, R = s - a
#     roll / yaw (hy, hr, ar):  a = (L + R) / 2,  s = (L - R) / 2   ->  L = a + s, R = a - s
# Worked (n3best ankle roll): L -0.0140, R +0.0513 -> a = +0.0186 (both ankles 1.07 deg the same way), s = -0.0327.
ENC_PITCH = ("hp", "kn", "ap")


def as_from_lr(j, L, R):
    return ((L - R) / 2, (L + R) / 2) if j in ENC_PITCH else ((L + R) / 2, (L - R) / 2)


def lr_from_as(j, a, s):
    return (s + a, s - a) if j in ENC_PITCH else (a + s, a - s)


def resolve_as(p):
    """a vector with a_<j> / s_<j> keys -> the same vector with enc_<j>_l / enc_<j>_r set from them (the a / s keys removed)"""
    q = dict(p)
    for j in LEG:
        if f"a_{j}" in q or f"s_{j}" in q:
            a0, s0 = as_from_lr(j, q.get(f"enc_{j}_l", 0.0), q.get(f"enc_{j}_r", 0.0))
            L, R = lr_from_as(j, q.pop(f"a_{j}", a0), q.pop(f"s_{j}", s0))
            q[f"enc_{j}_l"], q[f"enc_{j}_r"] = L, R
    return q

SCALE = {"tilt": 0.5, "sway": 0.3, "drift": 0.03, "yawrate": 2.0, "posture": 0.02, "stops": 1.5, "rock": 1.5, "trace": 1.0, "rate": 0.6, "lift": 1.0, "rest": 0.5}
WEIGHT = {"tilt": 1.0, "sway": 0.5, "drift": 1.0, "posture": 0.5, "stops": 1.0, "trace": 1.0, "gait": 1.0, "rest": 1.0}
GROUP = {"yawrate": "drift", "rock": "stops", "rate": "gait", "lift": "gait"}       # a statistic with its own scale -> the group it is weighed in
# ── the SECOND score J2 (2026-11-30 night; J above is unchanged and is reported beside it) ──────────────────────────────────────────
#   drift     the sim side read with the ROBOT's leg odometry too (keys odrift / oyawrate; J's drift keeps the sim's true motion), so
#             both sides carry the same odometry error (leg odometry vs the sim's truth: +8 mm/s forward / -5 backward on average)
#   straight  NEW: the lateral velocity of each straight block (fwd / back, every segment vy = 0 and wz = 0 as the user sent it), leg
#             odometry on both sides, scale 0.03 m/s, weight 1 -- the drift group holds 2 such entries among ~20 per run
#   stops     the steps in the 4 s after a stop (scale 1.5) as before, weight 1 -> 1.5
#   rock      the roll's swing after a stop (scale 1.5 deg) as its OWN group, weight 1.5 (in J it is averaged into stops)
#   J2_run = sum_g w_g mean_k min(((sim_k - robot_k) / s_g)^2, 16) / sum_g w_g,   w: tilt 1, sway .5, drift 1, posture .5, stops 1.5,
#            rock 1.5, trace 1, gait 1, rest 1, straight 1 (sum 10); stops + rock = 30 % of J2 (J: stops 1 of 7 = 14 %)
# Worked: the robot takes 6 steps after a stop, the sim 1 -> ((1 - 6) / 1.5)^2 = 11.1 on that entry; weighed 1.5 / 10 instead of 1 / 7.
SCALE.update({"odrift": 0.03, "oyawrate": 2.0, "straight": 0.03})
WEIGHT2 = {"tilt": 1.0, "sway": 0.5, "drift": 1.0, "posture": 0.5, "stops": 1.5, "rock": 1.5, "trace": 1.0, "gait": 1.0, "rest": 1.0, "straight": 1.0}
GROUP2 = {"odrift": "drift", "oyawrate": "drift", "drift": "-", "yawrate": "-", "rate": "gait", "lift": "gait"}   # "-" = not in J2
# ── the SPEED-BIN side read-out JV and the THIRD score J3 (2026-12-01; J and J2 above are unchanged and reported beside them) ─────────
#   Every 20 ms sample of a straight user command (vy = wz = 0, vx != 0) that has held the same direction and speed bin for >= 0.5 s
#   is pooled per run into the bin of its |vx| (VBINS: <0.15, 0.15-0.225, 0.225-0.325, >= 0.325 m/s; f = forward, b = backward); a bin
#   with >= 1 s of samples gives two entries, the same statistic on robot and sim:
#     vroll   the mean roll in the bin MINUS the balance stand's (deg, + = right side down)              scale 1.0 deg
#     vlat    the body-frame lateral velocity in the bin, leg odometry on both sides (m/s, + = left)   scale 0.05 m/s
#   (the scales = the robot's own spread between two runs of one policy: s6_seed_cover f35 1130cov -1.90 deg / +39 mm/s, 1201tel
#   -2.70 / +148; f20 -1.01 / +2 vs -0.29 / -37). JV_run = mean_k min(((sim_k - robot_k) / s)^2, 16) over the run's entries;
#   J3_run = J2_run's groups + the group vbin (= JV_run) at weight 2 (sum 12). Worked: robot f35 -2.70 deg, sim +0.13 ->
#   ((0.13 + 2.70) / 1.0)^2 = 8.0 on that entry. A run without a straight bin has no JV and J3 = J2 there.
VBINS = ((0.0, 0.15, "10"), (0.15, 0.225, "20"), (0.225, 0.325, "25"), (0.325, 9.0, "35"))
VHOLD = 0.5
SCALE.update({"vroll": 1.0, "vlat": 0.05})
WEIGHT3 = {**WEIGHT2, "vbin": 2.0}
GROUP3 = {**GROUP2, "vroll": "vbin", "vlat": "vbin"}
SCORE = "J"            # the search's objective: "J" (the score of 2026-11-25..30), "J2" or "J3" (2026-12-01)
WALK = ""              # eval --walk (2026-12-02): another walk policy on every run's timeline (the robot side stays the run's)
YAW = "sim"            # "sim": the rig's MovementModule runs its own yaw-hold on the sim's heading (every replay before 2026-11-30 night);
                       # "robot": the rig's yaw-hold is OFF and the plan carries the robot's SENT wz (robot_wz_plan)
ROBOT_V = 3            # robot_<run>.json cache version (2: + odrift / oyawrate / straight keys; 3: + vroll / vlat / vfwd, 2026-12-01)
CAP_E2 = 16.0
SLOTS = tuple(range(40, 52))
GAP_S = 8.0
GANTRY_LOOP_MS = 0.0   # search / eval --gantry-loop-ms (2026-12-08): the hanging replay runs at delay_ms - this (the motor path alone)
GANTRY_W = 0.0         # search / eval --gantry W (2026-12-07): the objective += W x JG, JG = tools/gantry_replay.py's score of the plant
#                        hung as on the gantry (13 joint recordings of 2026-12-07; friction, stick band, delay, low-f gain, fn, damping)
_kin_lock = threading.Lock()
_kin = [None]


def bag_of(run):
    """the run's bag dir: ~/robot_bags/bag_<stamp>, or (2026-12-01: the Bag tab starts ~10 s after the tab folder) the bag of the same
    date and name 0..60 s after the tab folder's stamp (bag_read.bag_dir_of); a path that does not exist when there is none"""
    import bag_read as br
    return br.bag_dir_of(os.path.join(RECS, "tabs_" + RUNS[run][0]), BAGS) or os.path.join(BAGS, "bag_" + RUNS[run][0])


def cap_of(run):
    import plant_fit as pf
    return pf.cap_frac_of("bag_" + RUNS[run][0])


def plan_of(run, yaw=None):
    """the replay plan the RIG runs: the tab log's (the user's commands; the rig's own yaw-hold steers) or, with YAW == "robot", the same
    plan whose spec carries the robot's sent wz (robot_wz_plan). The score's blocks always come from the user's segments."""
    if (yaw or YAW) == "robot":
        return robot_wz_plan(run)
    return os.path.join(RECS, "tabs_" + RUNS[run][0], "replay_plan.json")


YH_Q = 0.002          # rad/s: the quantum of the replayed yaw-hold command (the robot's wz_sent = K err, K 1.0: 0.002 rad of heading)


def robot_wz_plan(run, force=False):
    """the run's replay plan with the robot's OWN yaw-hold turn commands (2026-11-30 night): MovementModule's yaw-hold (K 1.0, deadband
    0.03 rad, clip 0.4 rad/s) turned the user's wz = 0 into wz_sent = K (yaw_ref - yaw) on the robot's IMU heading, and the bag's
    /MovementModule/cmd_applied = [vx, vy, wz_sent, wz_user, stamp] holds it at 50 Hz. On the replay's 20 ms grid t_k:
        wz(t_k) = wz_user(plan, t_k) + q(wz_sent - wz_user)(bag, the last sample at or before t_k + 10 ms),   q = round to YH_Q
    while the user's wz is 0 (any user wz released the hold on the robot: then wz = the user's). vx / vy stay the plan's. The rig then
    runs with ARCHB_YAW_HOLD=0 (replay_run.sh --yawhold 0), so the sim gets the robot's turn commands whatever its own heading does.
    The plan's "segments" (what the score blocks on) stay the user's; only "spec" (what the rig runs) changes. -> path (cached)"""
    import bag_read as br
    import replay_align as ra
    src = os.path.join(RECS, "tabs_" + RUNS[run][0], "replay_plan.json")
    out_d = os.path.join(OUT, "yawhold", run)
    out = os.path.join(out_d, "replay_plan.json")
    if os.path.exists(out) and not force:
        return out
    plan = json.load(open(src))
    B = br.load(bag_of(run))
    al = br.align(B, plan, os.path.dirname(plan["log"]))
    tb = B["cmd_t"] - al["t_switch"]
    C = B["cmd"].astype(np.float64)
    if C.shape[1] < 4 or not np.all(B["cmd_w"] >= 4):
        raise SystemExit(f"{run}: cmd_applied has no wz_sent column")
    n = int(round(plan["duration"] / 0.02))
    rows, prev = [], None
    for k in range(n):
        tk = round(k * 0.02, 2)
        vx, vy, wz, _ = ra.cmd_at(plan["segments"], tk + 1e-6)
        j = int(np.searchsorted(tb, tk + 0.010, side="right")) - 1
        yh = 0.0
        if wz == 0.0 and j >= 0 and abs(C[j, 3]) < 1e-3:
            yh = round(float(C[j, 2] - C[j, 3]) / YH_Q) * YH_Q
        cmd = (vx, vy, round(wz + yh, 4))
        if prev is not None and cmd == prev[0]:
            prev[1] += 1
        else:
            prev = [cmd, 1]
            rows.append(prev)
    segs, t0 = [], 0.0
    for i, ((vx, vy, wz), m) in enumerate(rows):
        segs.append(f"{'stand' if not (vx or vy or wz) else 'y%03d' % i}:{vx:g}:{vy:g}:{wz:g}:{round(m * 0.02, 2):g}")
    yp = dict(plan)
    yp["spec"] = ",".join(segs)
    yp["spec_source"] = (f"robot_wz_plan 2026-11-30 night: the user's vx / vy / wz + the robot's yaw-hold wz (bag cmd_applied wz_sent - wz_user, "
                         f"quantum {YH_Q} rad/s); the rig runs with ARCHB_YAW_HOLD=0")
    # the check against the tab log's 0.5 Hz yaw-hold lines ("yaw-hold err=... -> wz=..."): the plan's wz at each line's time
    import re
    rx = re.compile(r"^(\d\d):(\d\d):(\d\d)\.(\d+) .*yaw-hold err=([+-][\d.]+) rad -> wz=([+-][\d.]+)")
    chk = []
    for line in open(plan["log"], errors="replace"):
        m = rx.match(line)
        if m:
            tt = int(m.group(1)) * 3600 + int(m.group(2)) * 60 + int(m.group(3)) + float("0." + m.group(4)) - plan["t_switch"]
            if 0.0 <= tt < plan["duration"]:
                k = int(np.floor(tt / 0.02 + 1e-9))
                acc = 0
                for (c, mm) in rows:
                    if acc + mm > k:
                        chk.append((round(tt, 2), float(m.group(6)), c[2]))
                        break
                    acc += mm
    d = [abs(a - b) for _, a, b in chk]
    yp["spec_check"] = {"n_lines": len(chk), "max_abs_diff": max(d) if d else None, "n_diff_gt_0.011": int(sum(x > 0.011 for x in d)),
                        "worst": sorted(chk, key=lambda c: -abs(c[1] - c[2]))[:5]}
    os.makedirs(out_d, exist_ok=True)
    json.dump(yp, open(out, "w"), indent=1)
    return out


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


def vbin_features(t, roll, odo, segs, t_end, excl, roll0):
    """the SPEED-BIN side read-out (2026-12-01, see VBINS): {vroll|<bin>|<phase>|roll, vlat|<bin>|<phase>|left, vfwd|<bin>|<phase>|fwd}
    with <bin> = f|b + the bin's name (f35 = forward at >= 0.325 m/s). roll0 = the balance stand's mean roll; odo = (x, y, psi) of the
    leg odometry. Samples after t_end or inside an excluded window do not count. vfwd (the forward speed reached) is not scored."""
    t0s = np.array([s["t0"] for s in segs])
    lab_seg = []
    for s in segs:                                                       # the bin of each user segment (None = not straight)
        lb = None
        if s["vx"] != 0 and s["vy"] == 0 and s["wz"] == 0:
            lb = next(("f" if s["vx"] > 0 else "b") + nm for lo, hi, nm in VBINS if lo <= abs(s["vx"]) < hi)
        lab_seg.append(lb)
    j = np.searchsorted(t0s, t + 1e-6, side="right") - 1
    lab = [None] * len(t)
    for k in range(len(t)):
        jk = j[k]
        if 0 <= jk < len(segs) and t[k] < segs[jk]["t0"] + segs[jk]["dur"] - 1e-9 and t[k] <= t_end \
                and not any(xa <= t[k] < xb for xa, xb in excl):
            lab[k] = lab_seg[jk]
    ok = np.zeros(len(t), bool)
    run0 = None                                                          # the time the current run of one label began
    for k in range(len(t)):
        if lab[k] is None:
            run0 = None
            continue
        if k == 0 or lab[k - 1] != lab[k]:
            run0 = t[k]
        ok[k] = t[k] - run0 >= VHOLD - 1e-6
    x, y, psi = odo
    F = {}
    for b in sorted({lab[k] for k in np.nonzero(ok)[0]}):
        sel = ok & np.array([lb == b for lb in lab])
        ks = np.nonzero(sel)[0]
        ks = ks[ks > 0]
        T = float(np.sum(t[ks] - t[ks - 1]))
        if T < 1.0:
            continue
        pm = 0.5 * (psi[ks] + psi[ks - 1])
        dx, dy = x[ks] - x[ks - 1], y[ks] - y[ks - 1]
        ph = "fwd" if b[0] == "f" else "back"
        F[f"vroll|{b}|{ph}|roll"] = float(roll[sel].mean() - roll0)
        F[f"vlat|{b}|{ph}|left"] = float(np.sum(-np.sin(pm) * dx + np.cos(pm) * dy) / T)
        F[f"vfwd|{b}|{ph}|fwd"] = float(np.sum(np.cos(pm) * dx + np.sin(pm) * dy) / T)
    return F


def features(t, Q, imu, Qfk, segs, t_end, excl=(), odo=None):
    """t[n] replay clock (0 = the policy switch), Q[n, 34] pelvis xyz + quat + the REPORTED joints, imu[n, 4] the REPORTED IMU quat,
    Qfk = the qpos the feet's FK uses (robot: the same; sim: the true one) -> {key: value}, key = group|block|phase|name.
    excl = [(start, end)] (EXCL): a moving block is cut at the window's start (its statistics end there, its stop is not scored) and
    the trace skips the window's seconds -- for the robot AND the sim, so both sides keep the same keys.
    odo = (x, y, psi) of the LEG ODOMETRY (2026-11-30 night; robot: its own Q, sim: legodo() on its reported joints + IMU) -> the J2 keys
    odrift / oyawrate (every moving block) and straight (the lateral velocity of each straight fwd / back block)."""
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
        if odo is not None:
            ox, oy, ops = odo
            do = rf.body_drift(t, ox, oy, ops, a, be)
            if do is not None:
                F[f"odrift|{i}|{p}|fwd"], F[f"odrift|{i}|{p}|left"] = do
                F[f"oyawrate|{i}|{p}|wz"] = float(np.degrees(np.interp(be, t, ops) - np.interp(a, t, ops)) / (be - a))
                if p in ("fwd", "back") and all(sg["vy"] == 0 and sg["wz"] == 0 for sg in segs if b0 - 1e-9 <= sg["t0"] < b1 - 1e-9):
                    F[f"straight|{i}|{p}|left"] = do[1]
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
    if odo is not None and "tilt|0|balance|roll" in F:                  # 2026-12-01: the speed-bin side read-out (not in J / J2)
        F.update(vbin_features(t, roll, odo, segs, t_end, excl, F["tilt|0|balance|roll"]))
    return F


def robot_features(run, force=False):
    """the robot side of a run (cached): the bag's IMU + reported joints + leg odometry at 50 Hz, up to 4 s after the last command"""
    f = os.path.join(OUT, f"robot_{run}.json")
    if os.path.exists(f) and not force:
        R0 = json.load(open(f))
        if R0.get("v", 1) >= ROBOT_V:
            return R0
    import bag_read as br
    import replay_robot as rr
    R = rr.load_robot(bag_of(run))
    t, Q, _ = rr.robot_state(R, "legodo", hz=50.0)
    imu = rr.qmul(Q[:, 3:7], rr.qz(Q[:, 19]))                           # pelvis -> torso IMU: R_imu = R_pelvis Rz(q_torso)
    segs = R["plan"]["segments"]
    t_cmd_end = max(s["t0"] + s["dur"] for s in segs if s["vx"] or s["vy"] or s["wz"])
    roll, pitch = br.lean_of(imu)
    fall = t[(t > 0) & ((np.abs(roll) > 15.0) | (np.abs(pitch) > 15.0))]
    t_end = float(min(t_cmd_end + 4.0, R["plan"]["duration"], t[-1] - 0.1, (fall[0] - 1.0) if len(fall) else np.inf))
    odo = (Q[:, 0], Q[:, 1], np.unwrap(br.yaw_of(Q[:, 3:7])))           # the robot's position IS its leg odometry
    out = {"run": run, "stamp": RUNS[run][0], "walk": R["plan"]["walk"], "t_end": t_end, "t_fall": float(fall[0]) if len(fall) else None,
           "cap": cap_of(run), "v": ROBOT_V, "F": features(t, Q, imu, Q, segs, t_end, EXCL.get(run, ()), odo)}
    os.makedirs(OUT, exist_ok=True)
    json.dump(out, open(f, "w"))
    return out


def has_bag(run):
    return os.path.isdir(bag_of(run))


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


def legodo(imu, q):
    """LEG ODOMETRY as the robot's (replay_robot.robot_state "legodo", 2026-11-30 night for the sim side of J2): pelvis attitude =
    IMU quat x Rz(-q_torso); the lower foot (4 mm hysteresis) is the stance foot held on the floor, the base moves by minus its sole
    centroid's displacement relative to the pelvis. imu[n, 4] the REPORTED torso IMU quat, q[n, 27] the REPORTED joints -> x, y, psi"""
    import bag_read as br
    import replay_robot as rr
    quat = rr.qmul(imu, rr.qz(-q[:, 12]))
    n = len(q)
    zmin, cen = np.empty((n, 2)), np.empty((n, 2, 3))
    with _kin_lock:
        if _kin[0] is None:
            _kin[0] = rr.Kin()
        for k in range(n):
            for f, (zm, c) in enumerate(_kin[0].feet(quat[k], q[k])):
                zmin[k, f], cen[k, f] = zm, c
    xy = np.zeros((n, 2))
    s = int(np.argmin(zmin[0]))
    for k in range(1, n):
        if zmin[k, 1 - s] < zmin[k, s] - 0.004:
            s = 1 - s
        xy[k] = xy[k - 1] - (cen[k, s, :2] - cen[k - 1, s, :2])
    return xy[:, 0], xy[:, 1], np.unwrap(br.yaw_of(quat))


def sim_features(d, p, t_end, excl=(), as_robot=False):
    """the sim side of a replay dir, the bag score's statistics. as_robot = read this sim exactly as the robot reads itself (the score's
    floor, 2026-11-30 night): position = its leg odometry, the feet's FK on the reported joints + IMU attitude."""
    t, Qt, Qr, imu, roll, pitch, t_fall, segs, info = sim_lean(d, p)
    te = min(t_end, t[-1] - 0.05, (t_fall - 0.5) if t_fall is not None else np.inf)
    odo = legodo(imu, Qr[:, 7:34])
    if as_robot:
        import replay_robot as rr
        Qo = Qr.copy()
        Qo[:, 0], Qo[:, 1] = odo[0], odo[1]
        Qo[:, 3:7] = rr.qmul(imu, rr.qz(-Qr[:, 19]))
        return features(t, Qo, imu, Qo, segs, te, excl, odo), t_fall, info
    return features(t, Qr, imu, Qt, segs, te, excl, odo), t_fall, info


def sim_tab_features(d, p, Rb, excl=()):
    """the sim side of a replay dir, the tab score's statistics read at the robot's LEAN instants Rb["ti"]"""
    t, Qt, Qr, imu, roll, pitch, t_fall, segs, info = sim_lean(d, p)
    te = min(Rb["t_end"], t[-1] - 0.05, (t_fall - 0.5) if t_fall is not None else np.inf)
    return tab_features(t, roll, pitch, np.asarray(Rb["ti"]), segs, te, False, excl), t_fall, info


def distance(Fr, Fs, weight=None, group=None):
    """J_run and its parts; a robot entry the sim does not have (it fell, or the replay died) costs the cap. weight / group = J's
    (WEIGHT, GROUP) or J2's (WEIGHT2, GROUP2); a key whose group has no weight is not in that score."""
    weight, group = weight or WEIGHT, group or GROUP
    G = {}
    for k, v in Fr.items():
        g = k.split("|")[0]
        gg = group.get(g, g)
        if gg not in weight:
            continue
        e2 = CAP_E2 if k not in Fs else min(((Fs[k] - v) / SCALE[g]) ** 2, CAP_E2)
        G.setdefault(gg, []).append(e2)
    parts = {g: float(np.mean(v)) for g, v in G.items()}
    J = sum(weight[g] * parts[g] for g in parts) / sum(weight[g] for g in parts)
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
# 2026-12-01: the per-side terms. The sim copy's SIM_GEAR_LOSS / SIM_GEAR_STICTION / SIM_GAIN take 6 values (hips, knees, ankles of the
# LEFT leg, then of the right) -- motor index -> group {0, 0, 0, 1, 2, 2, 3, 3, 3, 4, 5, 5} -- and SIM_FLEX one value per motor index.
SIDE_JOINTS = {"hip": ("hip_yaw", "hip_pitch", "hip_roll"), "knee": ("knee",), "ankle": ("ankle_pitch", "ankle_roll")}
DFLEX_IDX = {"hp": (1, 7), "kn": (3, 9), "ap": (4, 10), "ar": (5, 11), "hr": (2, 8), "hy": (0, 6)}        # joint -> (left, right) motor index
TS_KNEE = 0.5                                                          # w_k / w_0 of the torque-speed limit
EFF_LIM = {"hy": ("hip_yaw", 200.0), "hp": ("hip_pitch", 200.0), "hr": ("hip_roll", 200.0), "kn": ("knee", 300.0), "ap": ("ankle_pitch", 60.0),
           "ar": ("ankle_roll", 40.0)}                              # the model's actuatorfrcrange (h1_2_comx06_armature_hand790.xml)


def one_sided(v6, p, pre):
    """add the one-sided terms <pre>_<g> to a 6-list (hips, knees, ankles left, then right) in place: + -> the left entry, - -> the right"""
    for gi, g in enumerate(SIDE_JOINTS):
        d = p[f"{pre}_{g}"]
        if d != 0:
            v6[gi + (0 if d > 0 else 3)] += abs(d)
    return v6


def rig_args(p, vtag, cap, fx=1.0):
    """-> (plant_variant.py arguments, replay_run.sh arguments); p = None is the exam's own plant. fx multiplies the flex and the
    play (the margin replays: the same plant with 30 % more of what tips it over)"""
    if p is None:
        return None, ["--cap", f"{cap:g}", "--gear", "0,0,0"]
    p = full(p)
    r = math.sqrt(p["lr_ratio"])
    fric = []
    for side, f in (("left", r), ("right", 1.0 / r)):
        for (j, g), jj in zip((("hip_yaw", "fric_hy"), ("hip_pitch", "fric_hp"), ("hip_roll", "fric_hr"), ("knee", "fric_knee"),
                               ("ankle_pitch", "fric_ankle"), ("ankle_roll", "fric_ankle")), LEG):
            pin = p[f"fj_{jj}_{side[0]}"]                               # 2026-12-07: a measured value wins over the group's
            fric.append(f"{side}_{j}={(pin if pin > 0 else max(p[g] * f, 0.0)):.4f}")
    if p["fj_torso"] > 0:
        fric.append(f"torso={p['fj_torso']:.4f}")
    damp = f"legs={p['damp_scale']:.4f}"
    for g, js in SIDE_JOINTS.items():                                   # 2026-12-01: one-sided extra viscous damping (ddamp_<g>)
        d = p[f"ddamp_{g}"]
        if d != 0:
            damp += "".join(f",{'left' if d > 0 else 'right'}_{j}={max(p['damp_scale'] + abs(d), 0.0):.4f}" for j in js)
    pv = [vtag, "--fric", ",".join(fric), "--damp", damp, "--armature-scale", f"legs={p['arm_scale']:.4f}",
          f"--torso-com={p['com_x']:.5f},{p['com_y']:.5f}", "--foot-mu", f"{p['foot_mu']:.4f}", "--contact-tc", f"{p['contact_tc']:.5f}", "--contact-dr", f"{p['contact_dr']:.4f}",
          f"--imu-rp={p['imu_roll']:.6f},{p['imu_pitch']:.6f}"]
    if p["fimp_ankle"] > 0:                                              # 2026-12-07: the ankle friction holds (see STOCK)
        pv += ["--fric-imp", f"ankles={p['fimp_ankle']:.4f}"]
    eff = [(f"{'left' if p[f'deff_{j}'] > 0 else 'right'}_{nm}", lim * (1.0 - min(abs(p[f"deff_{j}"]), 0.95))) for j, (nm, lim) in EFF_LIM.items()
           if p[f"deff_{j}"] != 0]                                     # 2026-12-01 evening: the one-sided torque limit (deff_<j>)
    if eff:
        pv += ["--effort", ",".join(f"{n}={v:.2f}" for n, v in eff)]
    if p["mass_leg"] != 1.0 or p["mass_torso"] != 1.0:
        pv += ["--mass", f"legs={p['mass_leg']:.5f},torso={p['mass_torso']:.5f}"]
    if p["foot_tor"] != STOCK["foot_tor"]:                               # 2026-11-30 night: foot yaw slip
        pv += ["--foot-tor", f"{p['foot_tor']:.6f}"]
    if p["sole_dmin"] > 0:                                               # 2026-11-30 night: the soft sole
        pv += ["--sole-solimp", f"{p['sole_dmin']:.4f},0.95,{p['sole_w']:.5f},0.5,2"]
    elif p["sole_soft"] > 0:
        sf = min(max(p["sole_soft"], 0.0), 1.0)
        pv += ["--sole-solimp", f"{0.9 - 0.6 * sf:.4f},0.95,{0.001 + 0.004 * sf:.5f},0.5,2"]
    gear = [p["loss_hip"] * r, p["loss_ka"] * r, p["loss_ka"] * r, p["loss_hip"] / r, p["loss_ka"] / r, p["loss_ka"] / r]
    one_sided(gear, p, "dloss")                                          # 2026-12-01: + the one-sided extra gear loss
    rr_ = ["--delay", str(int(math.floor(p["delay_ms"] / 2.0 + 0.5))), "--cap", f"{cap:g}", "--gear", ",".join(f"{max(g, 0.0):.4f}" for g in gear),
           "--enc", " ".join(f"{o:.5f}" for o in enc_vec(p))]
    if any(p[f"dstic_{g}"] != 0 for g in SIDE_JOINTS):                  # 2026-12-01: per side (6 values: hips, knees, ankles L then R)
        st = [p["stic_hip"], p["stic_ka"], p["stic_ka"]] * 2
        one_sided(st, p, "dstic")
        rr_ += ["--stiction", ",".join(f"{max(v, 0.0):.4f}" for v in st)]
    elif p["stic_hip"] > 0 or p["stic_ka"] > 0:
        rr_ += ["--stiction", ",".join(f"{max(v, 0.0):.4f}" for v in (p["stic_hip"], p["stic_ka"], p["stic_ka"]))]
    flex = [(i, p[k] * fx) for k, ii in (("flex_ap", (4, 10)), ("flex_ar", (5, 11)), ("flex_hr", (2, 8)), ("flex_hy", (0, 6))) for i in ii if p[k] > 0]
    if any(p[f"dflex_{j}"] != 0 for j in DFLEX_IDX):                     # 2026-12-01: one-sided extra flex, summed per motor index
        fd = dict(flex)
        for j, (il, ir) in DFLEX_IDX.items():
            d = p[f"dflex_{j}"]
            if d != 0:
                i = il if d > 0 else ir
                fd[i] = fd.get(i, 0.0) + abs(d) * fx
        flex = list(fd.items())
    if flex:
        rr_ += ["--flex", ",".join(f"{i}:{k:.6f}" for i, k in flex)]
    play = [(i, p[k] * fx) for k, ii in (("play_ap", (4, 10)), ("play_ar", (5, 11)), ("play_hr", (2, 8)), ("play_hy", (0, 6))) for i in ii if p[k] > 0]
    if play:
        rr_ += ["--play", ",".join(f"{i}:{k:.6f}" for i, k in play)]
    ts = {}                                                              # 2026-12-01 night: the torque-speed limit (its own sim copy)
    for j in ("hr", "ar", "ap", "kn"):
        il, ir = DFLEX_IDX[j]
        lim = EFF_LIM[j][1]
        if p[f"tss_{j}"] != 0:
            ts[il] = ts[ir] = abs(p[f"tss_{j}"])
        if p[f"ts_{j}"] != 0:
            ts[il if p[f"ts_{j}"] > 0 else ir] = abs(p[f"ts_{j}"])
    if ts:
        lim_of = {i: EFF_LIM[j][1] for j in ("hr", "ar", "ap", "kn") for i in DFLEX_IDX[j]}
        rr_ += ["--tspeed", ",".join(f"{i}:{lim_of[i]:g}:{TS_KNEE * w:.4f}:{w:.4f}" for i, w in sorted(ts.items()))]
        if p["ts_v"] != 1.0:
            rr_ += ["--tspeed-v", f"{p['ts_v']:.4f}"]
    if any(p[f"dgain_{g}"] != 0 for g in SIDE_JOINTS):                  # 2026-12-01: per side, gain_L = g (1 + d), gain_R = g (1 - d)
        gl = [p[f"gain_{g}"] * (1.0 + p[f"dgain_{g}"]) for g in SIDE_JOINTS] + [p[f"gain_{g}"] * (1.0 - p[f"dgain_{g}"]) for g in SIDE_JOINTS]
        rr_ += ["--gain", ",".join(f"{v:.4f}" for v in gl)]
    elif any(p[k] != 1.0 for k in ("gain_hip", "gain_knee", "gain_ankle")):
        rr_ += ["--gain", ",".join(f"{p[k]:.4f}" for k in ("gain_hip", "gain_knee", "gain_ankle"))]
    # 2026-11-30 night: the damped series compliance (its own sim copy, tools/r2s_sea_build.sh); the margin replays scale its k like the flex
    sea = [(i, p[k] * fx, p[k + "_d"], p[k + "_max"]) for k, ii in (("sea_ap", (4, 10)), ("sea_ar", (5, 11))) for i in ii if p[k] > 0]
    if sea:
        rr_ += ["--sea", ",".join(f"{i}:{k:.6f}:{d:.4f}:{m:.5f}" for i, k, d, m in sea)]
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

    @staticmethod
    def machine_ok():
        """2026-11-30 night: no launch while this PC has < 8 GB available or /dev/shm (FastRTPS segments) is > 85 % full"""
        try:
            av = next(int(l.split()[1]) for l in open("/proc/meminfo") if l.startswith("MemAvailable:")) / 1048576.0
            st = os.statvfs("/dev/shm")
            shm = 1.0 - st.f_bavail / float(st.f_blocks)
            return av > 8.0 and shm < 0.85
        except Exception:
            return True

    def launch_turn(self):
        """wait for this launch's turn: GAP_S after the last one, no exam running, memory and /dev/shm in bounds"""
        while True:
            with self.lock:
                if time.time() - self.last >= GAP_S:
                    if self.exam_running():
                        self.waited_exam += 5.0
                    elif not self.machine_ok():
                        self.waited_machine = getattr(self, "waited_machine", 0.0) + 5.0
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
        if bag:
            o["J2"], o["parts2"] = distance(Rb["F"], Fs, WEIGHT2, GROUP2)
            o["straight"] = {k: [Rb["F"][k], Fs.get(k)] for k in Rb["F"] if k.startswith("straight|")}
            # 2026-12-01: J3 (J2 + the speed-bin group) and JV (that group alone; None = the run has no straight speed bin)
            o["J3"], o["parts3"] = distance(Rb["F"], Fs, WEIGHT3, GROUP3)
            o["JV"] = o["parts3"].get("vbin")
            o["vbin"] = {k: [Rb["F"][k], Fs.get(k)] for k in Rb["F"] if k.startswith(("vroll|", "vlat|", "vfwd|"))}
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
        o["J2"] = o["J3"] = CAP_E2
        if bag and any(k.startswith(("vroll|", "vlat|")) for k in Rb["F"]):
            o["JV"] = CAP_E2
    et = enc_landing(d)
    if et is not None:
        o["enc_t"] = et
        if et > 1e-6:
            o["enc_late"] = et                           # the offsets landed after sim 0: not the plant's own run -> rerun it
    yf = os.path.join(d, "yawhold.txt")
    o["yawhold"] = open(yf).read().strip() if os.path.exists(yf) else "rig"
    return o


def enc_landing(d):
    """the sim time at which the plant's encoder offsets landed (the sim log's first [ENC] line; every replay so far: 0.000, sent while
    the lock-step sim still waits for its first command). None = no offsets sent / no line."""
    import re
    f = os.path.join(d, "enc_sim.log")
    if not os.path.exists(f):
        return None
    for l in open(f, errors="replace"):
        m = re.search(r"sim_t=([\d.]+)", l)
        if m:
            return float(m.group(1))
    return None


def needs_rerun(o):
    return bool(o.get("dropped_frames")) or bool(o.get("enc_late"))


def evaluate(p, tag, runs, rigs, keep=False, log=None, margin=None, reruns=2):
    """one trial: the scene variant, one replay per run (in parallel on free rigs), the features, J (and J2). -> dict
    margin = (runs, fx): after a clean nominal pass, those runs are replayed with flex and play x fx; a fall or a replay that never
    engages there adds MARGIN_PEN / len(runs) to J (res["J_nom"] keeps the nominal score).
    2026-11-30 night: a replay with a dropped lock-step frame or late encoder offsets is not the plant's own run: it is replayed again
    (up to `reruns` times; res["reruns"] counts them). YAW == "robot": the robot's yaw-hold commands, the rig's own hold off."""
    vtag = "cl" + "".join(c for c in tag if c.isalnum())
    scene = None
    if p is not None:
        pv, _ = rig_args(p, vtag, 1.0)
        scene = subprocess.run([sys.executable, os.path.join(HERE, "plant_variant.py")] + pv, capture_output=True, text=True, check=True).stdout.split()[0]
    yh = ["--yawhold", "0"] if YAW == "robot" else []

    def launch(run, k, rtag, fx=1.0):
        rigs.launch_turn()
        _, ra_ = rig_args(p, vtag, cap_of(run), fx)
        d = os.path.join(LR, rtag)
        shutil.rmtree(d, ignore_errors=True)
        cmd = ["bash", os.path.join(HERE, "replay_run.sh"), plan_of(run)] + (["--scene", scene] if scene else []) + ra_ + yh \
            + (["--walk", WALK or RUNS[run][1]] if (WALK or RUNS[run][1]) else []) + ["--tag", rtag, "--record", "--instance", str(k)]
        lf = open(os.path.join(OUT, "launch", f"{rtag}.log"), "w")
        return d, subprocess.Popen(cmd, stdout=lf, stderr=subprocess.STDOUT, cwd=ROOT), time.time()

    res = {"tag": tag, "runs": {}, "J": None, "reruns": 0, "yaw": YAW}

    def gantry():
        """the plant hung as on the gantry (its own process: MuJoCo only, no rig) -> gantry_replay.py's score dict"""
        base = os.path.join(OUT, "launch", f"gantry_{tag}")
        json.dump({"params": {k: float(v) for k, v in p.items()}}, open(base + "_p.json", "w"))
        r = subprocess.run([sys.executable, os.path.join(HERE, "gantry_replay.py"), "--plant", base + "_p.json", "--tag", "g" + vtag,
                            "--score", base + ".json", "--loop-ms", f"{GANTRY_LOOP_MS:g}"], capture_output=True, text=True)
        try:
            G = json.load(open(base + ".json"))
            G.pop("bridge", None)
        except (OSError, ValueError):
            G = {"JG": 16.0, "error": (r.stderr or r.stdout)[-400:]}
        for f in (base + "_p.json",) + (() if keep else (base + ".json",)):
            try:
                os.remove(f)
            except OSError:
                pass
        return G
    gex = cf.ThreadPoolExecutor(1)
    gfut = gex.submit(gantry) if GANTRY_W > 0 and p is not None else None

    def one(run):
        """one run's replay on ONE rig taken when it starts and given back when it ends (2026-11-30 night: trials no longer hold all
        their rigs at once, so two trials share the slots without idle rigs; nothing is held while waiting -> no lock-out); a replay
        that is not the plant's own (dropped frame, late offsets) is replayed again, up to `reruns` times"""
        n = 0
        while True:
            k = rigs.reserve(1)[0]
            try:
                d, pr, w0 = launch(run, k, f"cl_{tag}_{run}")
                rc = pr.wait()
            finally:
                rigs.release(k)
            o = {"rc": rc, "wall": time.time() - w0, "instance": k}
            o.update(score_dir(run, d, p))
            again = needs_rerun(o) and n < reruns
            if not keep and not again:
                shutil.rmtree(d, ignore_errors=True)
            if not again:
                o["reruns"] = n
                return o
            n += 1

    with cf.ThreadPoolExecutor(len(runs)) as ex:
        for run, o in zip(runs, ex.map(one, runs)):
            res["runs"][run] = o
            res["reruns"] += o["reruns"]
    res["J_nom"] = float(np.mean([o["J"] for o in res["runs"].values()]))
    res["J2_nom"] = float(np.mean([o.get("J2", CAP_E2) for o in res["runs"].values()]))
    res["J3_nom"] = float(np.mean([o.get("J3", CAP_E2) for o in res["runs"].values()]))
    jv = [o["JV"] for o in res["runs"].values() if o.get("JV") is not None]
    res["JV"] = float(np.mean(jv)) if jv else None                       # 2026-12-01: the mean over the runs that have a speed bin
    clean = all("error" not in o and o.get("sim_fall") is None for o in res["runs"].values())
    if margin and p is not None and clean:
        mruns, fx = margin

        def mone(run):
            k = rigs.reserve(1)[0]
            try:
                d, pr, _ = launch(run, k, f"cl_{tag}m_{run}", fx)
                pr.wait()
            finally:
                rigs.release(k)
            try:
                t_fall = sim_lean(d, p)[6]
                v = "ok" if t_fall is None else f"fall {t_fall:.0f}s"
            except Exception as e:
                v = "dead " + repr(e)[:60]
            if not keep:
                shutil.rmtree(d, ignore_errors=True)
            return v
        with cf.ThreadPoolExecutor(len(mruns)) as ex:
            res["margin"] = dict(zip(mruns, ex.map(mone, mruns)))
        res["margin_fail"] = sum(v != "ok" for v in res["margin"].values())
    if scene and not keep:
        for f in (scene, scene.replace("scene_", "h1_2_").replace("_desk.xml", ".xml")):
            try:
                os.remove(os.path.join(H12, f))
            except OSError:
                pass
    pen = MARGIN_PEN * res["margin_fail"] / len(margin[0]) if res.get("margin_fail") else 0.0
    res["J"] = res["J_nom"] + pen
    res["J2"] = res["J2_nom"] + pen
    res["J3"] = res["J3_nom"] + pen
    res["obj"] = res[SCORE]
    if gfut is not None:                                                 # 2026-12-07: + the gantry term
        G = gfut.result()
        res["JG"], res["gantry"] = G["JG"], {k: G[k] for k in ("entries", "joints", "error") if k in G}
        res["obj"] = res[SCORE] + GANTRY_W * G["JG"]
    gex.shutdown(wait=False)
    return res


def line_of(res):
    out = []
    for run, o in res["runs"].items():
        if "error" in o:
            out.append(f"{run} FAILED {o['error'][:60]}")
            continue
        st = o.get("steps_sim"), o.get("steps_robot")
        out.append(f"{run} J {o['J']:.2f}" + (f" J2 {o['J2']:.2f}" if "J2" in o else "") + (f" JV {o['JV']:.2f}" if o.get("JV") is not None else "") + f" r {o.get('r_roll', float('nan')):+.2f} rmse {o.get('rmse_roll', float('nan')):.2f} lean {o['lean_sim']:+.2f}/{o['lean_robot']:+.2f}"
                   f" steps {st[0]}/{st[1]}" + (f" FALL {o['sim_fall']:.0f}s" if o["sim_fall"] is not None else "")
                   + (f" DROPPED {o['dropped_frames']}" if o.get("dropped_frames") else "") + (f" ENC_LATE {o['enc_late']}" if o.get("enc_late") else ""))
    mg = f" (nominal {res['J_nom']:.3f}; margin {res['margin']})" if res.get("margin") is not None else ""
    return (f"obj {res['obj']:.3f} JG {res['JG']:.3f}{' GANTRY FAILED' if 'error' in res.get('gantry', {}) else ''} " if res.get("JG") is not None else "") \
        + f"J {res['J']:.3f}" + (f" J2 {res['J2']:.3f}" if res.get("J2") is not None else "") \
        + (f" J3 {res['J3']:.3f}" if res.get("J3") is not None else "") + (f" JV {res['JV']:.3f}" if res.get("JV") is not None else "") \
        + f"{mg}" + (f" reruns {res['reruns']}" if res.get("reruns") else "") + " | " + " | ".join(out)


def vbin_line(res):
    """the speed-bin read-out of a trial, one item per run and bin: <bin> roll sim/robot deg, lateral sim/robot mm/s (2026-12-01)"""
    out = []
    for run, o in res["runs"].items():
        vb = o.get("vbin") or {}
        for k in sorted(k for k in vb if k.startswith("vroll|")):
            b = k.split("|")[1]
            kl = next((x for x in vb if x.startswith(f"vlat|{b}|")), None)
            rs, rr_ = vb[k][1], vb[k][0]
            ls, lr = (vb[kl][1], vb[kl][0]) if kl else (None, None)
            f = lambda v, m=1.0, fm="+.2f": "-" if v is None else format(v * m, fm)
            out.append(f"{run}:{b} roll {f(rs)}/{f(rr_)} lat {f(ls, 1000, '+.0f')}/{f(lr, 1000, '+.0f')}")
    return "  ".join(out)


def vtable_cmd(a):
    """the speed-bin read-out side by side (2026-12-01): eval / rescore / scan jsons -> per run and bin the robot's roll vs the balance
    stand and lateral velocity, then each json's sim value (a scan json: one column per variant)"""
    cols = []
    for f in a.files.split(","):
        J = json.load(open(f))
        if "runs" in J:
            cols.append((os.path.basename(f).replace("eval_", "").replace(".json", ""), J["runs"]))
        else:
            cols += [(nm, v["runs"]) for nm, v in J.items()]
    keys = []
    for _, R in cols:
        for run, o in R.items():
            for k in (o.get("vbin") or {}):
                if k.startswith("vroll|") and (run, k.split("|")[1]) not in keys:
                    keys.append((run, k.split("|")[1]))
    print("run:bin | robot roll / lat | " + " | ".join(nm for nm, _ in cols))
    for run, b in keys:
        ph = "fwd" if b[0] == "f" else "back"
        rob = next(((o["vbin"][f"vroll|{b}|{ph}|roll"][0], o["vbin"][f"vlat|{b}|{ph}|left"][0]) for _, R in cols for r2, o in R.items()
                    if r2 == run and f"vroll|{b}|{ph}|roll" in (o.get("vbin") or {})), (None, None))
        cells = []
        for _, R in cols:
            vb = (R.get(run) or {}).get("vbin") or {}
            s1, s2 = (vb.get(f"vroll|{b}|{ph}|roll") or [None, None])[1], (vb.get(f"vlat|{b}|{ph}|left") or [None, None])[1]
            cells.append("-" if s1 is None else f"{s1:+.2f} / {1000 * s2:+.0f}")
        print(f"{run}:{b} | {rob[0]:+.2f} / {1000 * rob[1]:+.0f} | " + " | ".join(cells))
    for nm, R in cols:
        jv = [o["JV"] for o in R.values() if o.get("JV") is not None]
        print(f"{nm}: JV mean {np.mean(jv):.3f} over {len(jv)} runs" if jv else f"{nm}: no JV")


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
    global GAP_S, TAB_TOO, YAW, WALK, GANTRY_W, GANTRY_LOOP_MS
    GAP_S, TAB_TOO, YAW, WALK, GANTRY_W, GANTRY_LOOP_MS = a.gap, a.tab_too, a.yaw, a.walk, a.gantry, a.gantry_loop_ms
    lo, hi = (int(v) for v in a.slots.split("-"))
    orphan_check(range(lo, hi + 1))
    rigs = Rigs(tuple(range(lo, hi + 1)))
    P = [(s, load_params(s)) for s in a.params.split(",")]
    for r in a.runs.split(","):
        plan_of(r)                                        # build the robot-wz plans once, before the threads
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
                print(f"    {run} [{o.get('mode')}]: parts {json.dumps({k: round(v, 2) for k, v in o.get('parts', {}).items()})} parts2 {json.dumps({k: round(v, 2) for k, v in o.get('parts2', {}).items()})} r_pitch {o.get('r_pitch')} bal sim {o.get('bal_sim')} robot {o.get('bal_robot')} wall {o['wall']:.0f} s"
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
        res["J2"] = res["J2_nom"] = float(np.mean([o.get("J2", CAP_E2) for o in res["runs"].values()]))
        res["J3"] = res["J3_nom"] = float(np.mean([o.get("J3", CAP_E2) for o in res["runs"].values()]))
        jv = [o["JV"] for o in res["runs"].values() if o.get("JV") is not None]
        res["JV"] = float(np.mean(jv)) if jv else None
        json.dump(res, open(os.path.join(OUT, f"eval_{a.tag}{i}_rescore{a.suffix}.json"), "w"), indent=1)
        print(f"[{spec}] {line_of(res)}  ({', '.join(r + ' ' + o['mode'] for r, o in res['runs'].items())})", flush=True)


def centroid_cmd(a):
    """the CENTROID of a search's best clean trials (2026-11-30 night; the n2 / n3 practice: the single best trial is a lucky sample, the
    mean of the top N generalises better): clean = every nominal replay without a fall and every margin replay "ok". The vector is
    written with its encoder offsets as enc_<j>_l / _r (an (a, s) search resolved), + two nudged copies for the chance spread
    (fric_hy +0.001 Nm, com_x +0.00002 m, as n3best's copies). -> <out>.json, <out>n1.json, <out>n2.json"""
    import optuna
    study = optuna.load_study(study_name=a.tag, storage=f"sqlite:///{os.path.join(OUT, f'study_{a.tag}.db')}")
    T = []
    for t in study.trials:
        if t.value is None or "params_full" not in t.user_attrs:
            continue
        mg = t.user_attrs.get("margin") or {}
        runs = t.user_attrs.get("runs") or {}
        if any(v != "ok" for v in mg.values()) or any(o.get("sim_fall") is not None or "error" in o for o in runs.values()):
            continue
        T.append(t)
    T.sort(key=lambda t: t.value)
    top = T[:a.top]
    keys = sorted(top[0].params)
    base = dict(top[0].user_attrs["params_full"])
    cen = {**base, **{k: float(np.mean([t.params[k] for t in top])) for k in keys}}
    cen = {k: v for k, v in full(cen).items()}
    note = (f"centroid of the {len(top)} best clean trials of search {a.tag} ({', '.join('t%d %.3f' % (t.number, t.value) for t in top)}); "
            f"free: {', '.join(keys)}; written {time.strftime('%F %T')}")
    json.dump({"params": cen, "note": note}, open(a.out + ".json", "w"), indent=1)
    for sfx, (k, dv) in (("n1", ("fric_hy", 0.001)), ("n2", ("com_x", 0.00002))):
        json.dump({"params": {**cen, k: cen[k] + dv}, "note": note + f"; nudged copy {sfx}: {k} {dv:+g}"}, open(a.out + sfx + ".json", "w"), indent=1)
    print(note)
    for k in keys:
        v = np.array([t.params[k] for t in top])
        print(f"{k:12s} centroid {np.mean(v):+.5f}  range {v.min():+.5f} .. {v.max():+.5f}")


def floor_cmd(a):
    """the score's FLOOR (2026-11-30 night): two near-identical sims against each other, one read exactly as the robot reads itself
    (sim_features as_robot: leg odometry, FK on the reported joints) and taken as "the robot". --a / --b = replay dirs with {run} in
    them, --pa / --pb = their parameter vectors; both directions are scored (A as the robot, then B). -> J and J2 per run and mean."""
    pa, pb = load_params(a.pa), load_params(a.pb)
    out = {}
    for run in a.runs.split(","):
        Rr = robot_features(run)
        da, db = a.a.format(run=run), a.b.format(run=run)
        row = {}
        for nm, (d1, p1, d2, p2) in (("A_as_robot", (da, pa, db, pb)), ("B_as_robot", (db, pb, da, pa))):
            Fr, tf1, _ = sim_features(d1, p1 or {}, Rr["t_end"], EXCL.get(run, ()), as_robot=True)
            Fs, tf2, _ = sim_features(d2, p2 or {}, Rr["t_end"], EXCL.get(run, ()))
            J, parts = distance(Fr, Fs)
            J2, parts2 = distance(Fr, Fs, WEIGHT2, GROUP2)
            row[nm] = {"J": J, "J2": J2, "parts": parts, "parts2": parts2, "falls": [tf1, tf2]}
        out[run] = row
        print(f"{run}: J {row['A_as_robot']['J']:.3f} / {row['B_as_robot']['J']:.3f}  J2 {row['A_as_robot']['J2']:.3f} / {row['B_as_robot']['J2']:.3f}  "
              f"parts2 A {json.dumps({k: round(v, 2) for k, v in row['A_as_robot']['parts2'].items()})}", flush=True)
    mJ = float(np.mean([r[k]["J"] for r in out.values() for k in r])); mJ2 = float(np.mean([r[k]["J2"] for r in out.values() for k in r]))
    print(f"floor: mean J {mJ:.3f}, mean J2 {mJ2:.3f} over {len(out)} runs x 2 directions")
    json.dump({"a": a.a, "pa": a.pa, "b": a.b, "pb": a.pb, "runs": out, "J": mJ, "J2": mJ2}, open(os.path.join(OUT, f"floor_{a.tag}.json"), "w"), indent=1)


def search_cmd(a):
    import optuna
    optuna.logging.set_verbosity(optuna.logging.WARNING)
    lo, hi = (int(v) for v in a.slots.split("-"))
    orphan_check(range(lo, hi + 1))
    os.makedirs(os.path.join(OUT, "launch"), exist_ok=True)
    runs = a.runs.split(",")
    for r in runs:
        robot_features(r)
    global SCORE, YAW, GANTRY_W, GANTRY_LOOP_MS
    SCORE, YAW, GANTRY_W, GANTRY_LOOP_MS = a.score, a.yaw, a.gantry, a.gantry_loop_ms
    if a.vbin_weight != WEIGHT3["vbin"]:                              # 2026-12-02: J3 with the speed-bin group weighed differently
        WEIGHT3["vbin"] = a.vbin_weight                                 # (this search process only; J and J2 unaffected)
    for r in runs + (a.margin_runs.split(",") if a.margin_runs else []):
        plan_of(r)
    base = full(load_params(a.base))
    for item in filter(None, a.bound.split(",")):                       # 2026-12-07: --bound delay_ms=6:10 = this search's own range
        k, lohi = item.split("=")
        assert k in SPACE, f"--bound {k}: not a search parameter"
        SPACE[k] = tuple(float(v) for v in lohi.split(":"))
        assert SPACE[k][0] < SPACE[k][1], f"--bound {item}: low < high"
    free = [k for k in (a.free.split(",") if a.free else SPACE) if k not in a.fix.split(",")]
    for k in free:                                                      # (a, s) of an encoder pair from the base's L / R
        if k[:2] in ("a_", "s_") and k[2:] in LEG and k not in base:
            a_, s_ = as_from_lr(k[2:], base[f"enc_{k[2:]}_l"], base[f"enc_{k[2:]}_r"])
            base[k] = a_ if k[0] == "a" else s_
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
            for k in free:                                              # 2026-12-01: a seed's (a, s) parts from its L / R, as the base's
                if k[:2] in ("a_", "s_") and k[2:] in LEG and k not in q:
                    a_, s_ = as_from_lr(k[2:], q[f"enc_{k[2:]}_l"], q[f"enc_{k[2:]}_r"])
                    q[k] = a_ if k[0] == "a" else s_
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
    say(f"## {time.strftime('%F %T')} search {a.tag}: runs {runs}, {len(free)} free parameters {free}, base {a.base}, pop {a.pop}, sigma0 {a.sigma0}, {a.par} trials in parallel, until {a.until}, objective {SCORE}{f' + {GANTRY_W:g} x JG (gantry)' if GANTRY_W > 0 else ''}, yaw {YAW}")
    best = min((t.value for t in study.trials if t.value is not None), default=np.inf)
    pending = {}
    dead = [0]                                                          # consecutive trials whose replays ALL died (2026-11-27: /dev/shm full)
    with cf.ThreadPoolExecutor(a.par) as ex:
        while True:
            while len(pending) < a.par and time.time() < dl and len(study.trials) < a.trials and not os.path.exists(os.path.join(OUT, f"STOP_{a.tag}")) and dead[0] < 4:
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
                t.set_user_attr("J", res["J"]); t.set_user_attr("J2", res.get("J2")); t.set_user_attr("reruns", res.get("reruns", 0))
                t.set_user_attr("J3", res.get("J3")); t.set_user_attr("JV", res.get("JV"))
                t.set_user_attr("JG", res.get("JG")); t.set_user_attr("gantry", (res.get("gantry") or {}).get("entries"))
                t.set_user_attr("params_full", {k: float(v) for k, v in p.items()})
                study.tell(t, res["obj"])
                star = ""
                if res["obj"] < best:
                    best, star = res["obj"], "  <-- best"
                    json.dump({"tag": a.tag, "trial": t.number, "J": res["J"], "J2": res.get("J2"), "J3": res.get("J3"), "JV": res.get("JV"), "JG": res.get("JG"), "gantry_w": GANTRY_W, "obj": res["obj"], "objective": SCORE, "best": {"params": p}, "runs": res["runs"]},
                              open(os.path.join(OUT, f"best_{a.tag}.json"), "w"), indent=1)
                say(f"{time.strftime('%T')} t{t.number} {line_of(res)}{star}")
                dead[0] = dead[0] + 1 if all("error" in o for o in res["runs"].values()) else 0
                if dead[0] >= 4:
                    say(f"{time.strftime('%T')} 4 trials in a row with every replay dead: no new trials (check /dev/shm, the rigs)")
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
    global GAP_S, YAW
    GAP_S, YAW = a.gap, a.yaw
    orphan_check(range(lo, hi + 1))
    os.makedirs(os.path.join(OUT, "launch"), exist_ok=True)
    rigs = Rigs(tuple(range(lo, hi + 1)))
    base = load_params(a.base)
    runs = a.runs.split(",")
    for r in runs:
        plan_of(r)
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
            out[nm] = {"J": res["J"], "J2": res.get("J2"), "J3": res.get("J3"), "JV": res.get("JV"), "params": p, "runs": res["runs"], "reruns": res.get("reruns", 0)}
            G = ("tilt", "sway", "drift", "posture", "stops", "trace", "gait", "rest")
            parts = {g: float(np.mean([o["parts"].get(g, CAP_E2) for o in res["runs"].values()])) for g in G}
            p2 = {g: float(np.mean([o.get("parts2", {}).get(g, CAP_E2) for o in res["runs"].values()])) for g in ("stops", "rock", "straight", "drift")}
            st = [o.get("steps_sim") for o in res["runs"].values()]
            print(f"{time.strftime('%T')} {nm:10s} J {res['J']:.3f} J2 {res.get('J2', float('nan')):.3f} | " + " ".join(f"{g} {parts[g]:.2f}" for g in G)
                  + " | J2: " + " ".join(f"{g} {p2[g]:.2f}" for g in p2) + " | steps sim " + " ".join(str(x[0]) + "/" + str(x[1]) if x else "-" for x in st)
                  + " | rate/lift/rock sim " + " ".join(f"{np.mean([o.get(q + '_sim') or 0 for o in res['runs'].values()]):.2f}" for q in ("rate", "lift", "rock"))
                  + " robot " + " ".join(f"{np.mean([o.get(q + '_robot') or 0 for o in res['runs'].values()]):.2f}" for q in ("rate", "lift", "rock"))
                  + " | r " + " ".join(f"{o.get('r_roll', float('nan')):+.2f}" for o in res["runs"].values()) + " | falls " + str(sum(o.get("sim_fall") is not None for o in res["runs"].values()))
                  + (f" | JV {res['JV']:.2f} J3 {res['J3']:.3f} | " + vbin_line(res) if res.get("JV") is not None else ""), flush=True)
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
    a.add_argument("--yaw", default="sim", choices=("sim", "robot"), help="robot: replay the robot's own yaw-hold wz, the rig's hold off (2026-11-30 night)")
    a.add_argument("--walk", default="", help="replay this vendored walk policy on every run's timeline instead of the run's own (2026-12-02)")
    a.add_argument("--gantry", type=float, default=0.0, help="W: also score the plant hung as on the gantry, obj = J + W x JG (2026-12-07)")
    a.add_argument("--gantry-loop-ms", type=float, default=0.0, help="the hanging replay runs at delay_ms - this, the motor path alone (2026-12-08; 0 = the whole delay)")
    a = sp.add_parser("rescore"); a.add_argument("--params", required=True); a.add_argument("--runs", required=True); a.add_argument("--tag", required=True)
    a.add_argument("--tab-too", action="store_true")
    a.add_argument("--suffix", default="", help="eval_<tag><i>_rescore<suffix>.json (2026-12-01: keep an earlier rescore file)")
    a = sp.add_parser("search"); a.add_argument("--tag", required=True); a.add_argument("--runs", default="1125a,surg2,cover,t58")
    a.add_argument("--base", default="v1mot"); a.add_argument("--seeds", default=""); a.add_argument("--fix", default=""); a.add_argument("--par", type=int, default=3)
    a.add_argument("--free", default="", help="only these parameters move (default: all of SPACE minus --fix)")
    a.add_argument("--bound", default="", help="k=lo:hi,... this search's own range of a parameter (2026-12-07: a measured value narrows it)")
    a.add_argument("--margin-runs", default="", help="runs replayed again with flex and play x --margin-x; a fall there costs J")
    a.add_argument("--margin-x", type=float, default=1.3)
    a.add_argument("--pop", type=int, default=16); a.add_argument("--sigma0", type=float, default=0.12); a.add_argument("--seed", type=int, default=20261126)
    a.add_argument("--until", default="06:15"); a.add_argument("--trials", type=int, default=100000)
    a.add_argument("--slots", default="40-51", help="replay instances, first-last"); a.add_argument("--gap", type=float, default=8.0)
    a.add_argument("--vbin-weight", type=float, default=2.0, help="J3's weight of the speed-bin group (2 = J3 as defined; 2026-12-02)")
    a.add_argument("--score", default="J", choices=("J", "J2", "J3"), help="the objective (J2: + straight-block drift, stops weighed up, 2026-11-30 night; J3: J2 + the speed-bin side read-out, 2026-12-01)")
    a.add_argument("--yaw", default="sim", choices=("sim", "robot"))
    a.add_argument("--gantry", type=float, default=0.0, help="W: the objective += W x JG, the plant hung as on the gantry (2026-12-07; 0 = the walks alone)")
    a.add_argument("--gantry-loop-ms", type=float, default=0.0, help="the hanging replay runs at delay_ms - this, the motor path alone (2026-12-08; 0 = the whole delay)")
    a = sp.add_parser("show"); a.add_argument("--tag", required=True); a.add_argument("--top", type=int, default=8)
    a = sp.add_parser("centroid"); a.add_argument("--tag", required=True); a.add_argument("--top", type=int, default=8); a.add_argument("--out", required=True)
    a = sp.add_parser("floor"); a.add_argument("--a", required=True); a.add_argument("--pa", required=True); a.add_argument("--b", required=True)
    a.add_argument("--pb", required=True); a.add_argument("--runs", required=True); a.add_argument("--tag", required=True)
    a = sp.add_parser("scan"); a.add_argument("--tag", required=True); a.add_argument("--base", required=True); a.add_argument("--vars", required=True)
    a.add_argument("--runs", default="1125a,enc02,t28w,t58"); a.add_argument("--par", type=int, default=3); a.add_argument("--slots", default="40-51"); a.add_argument("--gap", type=float, default=8.0)
    a.add_argument("--yaw", default="sim", choices=("sim", "robot"))
    a = sp.add_parser("lm"); a.add_argument("--tag", required=True); a.add_argument("--runs", default="1125a,enc02,t28w,t58"); a.add_argument("--start", required=True)
    a.add_argument("--fix", default=""); a.add_argument("--par", type=int, default=2); a.add_argument("--h", type=float, default=0.08)
    a.add_argument("--lam", type=float, default=1.0); a.add_argument("--maxstep", type=float, default=0.25); a.add_argument("--until", default="06:15")
    a.add_argument("--slots", default="52-59"); a.add_argument("--gap", type=float, default=8.0)
    a = sp.add_parser("vtable"); a.add_argument("files", help="comma list of eval / rescore / scan jsons")
    args = ap.parse_args()
    {"robot": robot_cmd, "eval": eval_cmd, "rescore": rescore_cmd, "search": search_cmd, "show": show_cmd, "lm": lm_cmd, "scan": scan_cmd, "floor": floor_cmd,
     "centroid": centroid_cmd, "vtable": vtable_cmd}[args.cmd](args)


if __name__ == "__main__":
    main()
