#!/usr/bin/env python3
"""plant_fit.py windows|selftest|fit|profile|evaluate|variant|score -- an automatic multi-parameter PLANT FIT of the rig's MuJoCo model
to the H1-2's walking, open loop, then a closed-loop check of the fitted plant (real2sim, 2026-11-25).

Replaces last night's hand-picked plant variants (results/REPLAY_MOTOR_2026-11-25.md) by ONE parameter vector of 15 numbers, fitted by
Optuna's CMA-ES sampler on short open-loop windows of the robot's own recordings (results/PLANT_FIT_2026-11-25.md).

The open-loop window (tools/actuator_id.py openloop_run, extended): the rig's scene model, MuJoCo python, dt 2 ms, started from the
ROBOT's full state at t0 and driven for H = 0.3 s by the robot's own targets through the Bridge's setter (slew, per-run TAU CAP, a
command delay), the arm gravity feed-forward the robot's Bridge applied, and the plant of the parameter vector:
    tau     = kp (w(t - L) - q_rep) - kd dq   (+ arm ff)          w = the wire command, q_rep = q_true + o (encoder offsets)
    tau_out = tau - eff |tau| tanh(dq / 0.05)                     (legs; load-dependent gear loss, as the r2s sim copy)
    + MJCF: frictionloss F (constant joint friction), damping b, armature, torso CoM, foot friction mu, contact solref time constant
Scored at 0.1 / 0.2 / 0.3 s: sim - robot of the IMU-equivalent roll / pitch (deg) and the 13 leg + torso joints (rad), each component
divided by the STOCK model's rms error on the training windows (J = 1.0 is the stock model, lower is better):
    J = mean over windows w, horizons h, components c of (e_whc / s_hc)^2

  ~/Projects/robot_projects/venvs/plantfit/bin/python tools/plant_fit.py windows          # the stratified window lists + their data
  nice -n 10 .../python tools/plant_fit.py selftest --gens 80                             # planted parameters -> recovered?
  nice -n 10 .../python tools/plant_fit.py fit --gens 100                                 # the robot fit
  nice -n 10 .../python tools/plant_fit.py profile|evaluate                               # 1-D profiles at the best, train / held-out
  .../python tools/plant_fit.py variant --tag pf1 --cap 1.0                                # the closed-loop plant variant + replay args
  .../python tools/plant_fit.py score                                                     # closed-loop criteria on the held-out runs
Outputs: logs/plant_fit/ (windows_*.json/.npz, study_*.db, *.json).

ROUND 2 (2026-11-25 night, results/PLANT_FIT_2026-11-25.md "Round 2"): 30 parameters (the 13 motor / contact / CoM knobs of round 1,
12 per-joint leg encoder zero offsets, a torso-IMU mount rotation, a load-dependent unseen flex at the ankles and the hip roll), windows
of H = 1.0 s scored at 0.1 / 0.2 / 0.3 / 0.5 / 0.75 / 1.0 s (window files windows_v2_*), a fall detector, squared errors capped at 25,
`stock` (the stock model's error growth with the horizon) and `hessian` (Gauss-Newton curvature of J: which parameters and which
COMBINATIONS the windows determine). Round 1's files (windows_train/held, fit_robotA/B, ...) were made by the 15-parameter version
of this file (commit f6cda9e) and are kept as they are.
"""
import argparse
import json
import math
import os
import re
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
ROOT = os.path.abspath(os.path.join(HERE, ".."))
OUT = os.path.join(ROOT, "logs", "plant_fit")
SCENE = os.path.abspath(os.path.join(ROOT, "..", "unitree_robots", "h1_2", "scene_comx06_armature_hand790_desk.xml"))
BAGS = os.path.expanduser("~/robot_bags")
RECS = os.path.expanduser("~/robot_recordings")

RUN_BAGS = {
    "cover": "bag_2026-11-24_160401_balance_lm7t_enc02_cover", "surg1": "bag_2026-11-24_161335_balance_lm7t_t58w_surg",
    "surg2": "bag_2026-11-24_161813_balance_lm7t_t58w_surg", "enc02": "bag_2026-11-23_091854_balance_lm7s_enc02",
    "t58": "bag_2026-11-23_092509_balance_s5_t58", "t94": "bag_2026-11-23_105404_balance_s5_t94",
    "t28w": "bag_2026-11-20_165257_balance_lm7r_encup_t28w", "1125a": "bag_2026-11-25_103646_balance_lm7t_t58w_surg",
    # held out
    "1125b": "bag_2026-11-25_105234_balance_lm7t_t58w_surg", "uni": "bag_2026-11-24_114159_balance_lm7t_enc02_uni",
}
TRAIN = ["cover", "surg1", "surg2", "enc02", "t58", "t94", "t28w", "1125a"]
HELD = ["1125b", "uni"]

DT = 0.002                       # the rig's physics frame
WTAG = "v2"                      # round 2's window files: windows_v2_{train,held}.{npz,json} (round 1's windows_{train,held} stay)
H = 1.0                          # window horizon (s); round 1: 0.3
HZN = (0.1, 0.2, 0.3, 0.5, 0.75, 1.0)   # scoring horizons (s); round 1: 0.1 / 0.2 / 0.3
NSTEP = int(round(H / DT))
HIDX = [int(round(h / DT)) for h in HZN]
ANCHOR_XY = (-8.0, 0.0)
NPRE = 9                         # wire history frames before t0 (delay up to 8 frames + 1 for the interpolation)
NFLEX = 50                       # + the 100 ms (5 low-pass time constants) of robot PD torque before t0: the flex state at t0
NHIST = NPRE + NFLEX             # wire frames stored before t0
FLEX_A = 0.1                     # the r2s sim copy's flex low-pass per 2 ms frame (20 ms time constant), SIM_FLEX
FLEX_LPW = FLEX_A * (1.0 - FLEX_A) ** np.arange(NFLEX - 1, -1, -1)   # the low-pass over NFLEX frames as weights (oldest first)
FLEX_LPW[0] = (1.0 - FLEX_A) ** (NFLEX - 1)                         # (started at the oldest frame's torque)
FALL_TILT = 30.0                 # deg: the torso's z axis this far from vertical = the open-loop sim has FALLEN (window stopped)
FALL_DZ = 0.30                   # m: or the pelvis this far below its start height
SEED = 20261125
STRATA = ["stand", "stop", "fwd", "back", "left", "right", "turnL", "turnR", "combined"]
TARGET = {"stand": 45, "stop": 60, "fwd": 40, "back": 30, "left": 40, "right": 40, "turnL": 40, "turnR": 40, "combined": 40}
STOP_S = 2.0                     # "stop" = the 2 s after a command drops to zero
GRID = 0.05                      # candidate start grid (s)
MIN_GAP = 0.1                    # two windows of one stratum and run at least this far apart
COMP = ["roll", "pitch", "LhY", "LhP", "LhR", "Lkn", "LaP", "LaR", "RhY", "RhP", "RhR", "Rkn", "RaP", "RaR", "tor"]
HIPS, KNEES, ANKLES = (0, 1, 2, 6, 7, 8), (3, 9), (4, 5, 10, 11)

# ── the parameter vector: name, low, high, stock value, log scale, unit, meaning ───────────────────────────────────────────────
PARAMS = [
    ("fric_hip",   0.0,   10.0,  0.2,   False, "Nm",   "constant joint friction (MJCF frictionloss), hips yaw / pitch / roll"),
    ("fric_knee",  0.0,   10.0,  0.2,   False, "Nm",   "constant joint friction, knees"),
    ("fric_ankle", 0.0,   4.0,   0.2,   False, "Nm",   "constant joint friction, ankles pitch / roll"),
    ("loss_hip",   0.0,   0.4,   0.0,   False, "-",    "load-dependent gear loss eff, hips: tau - eff |tau| tanh(dq / 0.05)"),
    ("loss_ka",    0.0,   0.4,   0.0,   False, "-",    "load-dependent gear loss eff, knees + ankles"),
    ("damp_scale", 0.5,   3.0,   1.0,   False, "x",    "joint viscous damping (MJCF damping, stock 1 Nm s/rad) scale, legs"),
    ("arm_scale",  0.5,   2.0,   1.0,   False, "x",    "rotor inertia (MJCF armature) scale, legs"),
    ("lr_ratio",   0.7,   1.4,   1.0,   True,  "L/R",  "left / right ratio of the friction AND the gear loss (L = x sqrt(r), R = x / sqrt(r))"),
    ("delay_ms",   4.0,   16.0,  4.0,   False, "ms",   "command delay MovementModule publish -> motor torque (rig FIFO 2 frames = 4 ms)"),
    ("com_y",      -0.03, 0.03,  0.0,   False, "m",    "torso_link centre of mass offset sideways (+ = left)"),
    ("com_x",      -0.03, 0.03,  0.0,   False, "m",    "torso_link centre of mass offset fore-aft (+ = forward)"),
    ("foot_mu",    0.4,   1.2,   1.0,   False, "-",    "foot-floor sliding friction coefficient"),
    ("contact_tc", 0.005, 0.04,  0.02,  True,  "s",    "foot-floor contact softness: solref time constant (damping ratio 1)"),
]
# round 2: per-joint encoder zero offsets of the 12 leg joints, SDK motor order (0..5 left, 6..11 right: hip yaw, hip pitch, hip roll,
# knee, ankle pitch, ankle roll); reported q = true q + o (tools/enc_patterns.py, the sim's --enc)
ENC = ["enc_hy_l", "enc_hp_l", "enc_hr_l", "enc_kn_l", "enc_ap_l", "enc_ar_l", "enc_hy_r", "enc_hp_r", "enc_hr_r", "enc_kn_r", "enc_ap_r", "enc_ar_r"]
for _i, _n in enumerate(ENC):
    _b = 0.10 if _i % 6 == 4 else 0.06
    PARAMS.append((_n, -_b, _b, 0.0, False, "rad", f"encoder zero offset, SDK motor {_i} (reported = true + o)"))
PARAMS += [
    # the torso IMU's mount rotation M = R_x(imu_roll) R_y(imu_pitch), in the TORSO frame:  R_reported = R_true M  (R = world <- frame;
    # the closed-loop rig rotates the MJCF `imu` site (torso_link, quat 1 0 0 0) by the same M: site quat = q_x(imu_roll) * q_y(imu_pitch)).
    # Sign: imu_roll > 0 -> the IMU reads ~imu_roll MORE roll (right side down) than the torso has; imu_pitch > 0 -> ~imu_pitch more
    # forward pitch. The gyro reads in the same rotated frame: omega_reported = M^T omega_torso.
    ("imu_roll",   -0.035, 0.035, 0.0,  False, "rad",  "torso IMU mount rotation about the torso x axis (R_rep = R_true R_x R_y)"),
    ("imu_pitch",  -0.035, 0.035, 0.0,  False, "rad",  "torso IMU mount rotation about the torso y axis"),
    # load-dependent angle the encoder does not see (soft sole / link flex), as the r2s sim copy's SIM_FLEX: reported q = true q +
    # k * tau_lp, tau_lp = that joint's PD torque after the gear loss, before the actuator clip, low-passed 0.1 per 2 ms frame; the
    # PD closes on the reported q (flex + encoder offset). Same k left and right.
    ("flex_ap",    0.0,   0.004, 0.0,   False, "rad/Nm", "unseen flex, ankle pitch (both legs): reported = true + k tau"),
    ("flex_ar",    0.0,   0.004, 0.0,   False, "rad/Nm", "unseen flex, ankle roll (both legs)"),
    ("flex_hr",    0.0,   0.002, 0.0,   False, "rad/Nm", "unseen flex, hip roll (both legs)"),
]
PNAMES = [p[0] for p in PARAMS]
STOCK = {p[0]: p[3] for p in PARAMS}
FLEX_IDX = {"flex_hr": (2, 8), "flex_ap": (4, 10), "flex_ar": (5, 11)}
# the self-test's planted values (chosen before any fit: robot-like guesses, away from stock and from the bounds; round 1's 13 unchanged)
PLANTED = {"fric_hip": 5.0, "fric_knee": 3.0, "fric_ankle": 1.5, "loss_hip": 0.20, "loss_ka": 0.10, "damp_scale": 1.8, "arm_scale": 1.3,
           "lr_ratio": 0.85, "delay_ms": 9.0, "com_y": 0.010, "com_x": -0.015, "foot_mu": 0.7, "contact_tc": 0.012,
           "enc_hy_l": 0.020, "enc_hp_l": -0.030, "enc_hr_l": 0.015, "enc_kn_l": 0.025, "enc_ap_l": 0.040, "enc_ar_l": -0.020,
           "enc_hy_r": -0.015, "enc_hp_r": 0.020, "enc_hr_r": -0.025, "enc_kn_r": -0.020, "enc_ap_r": -0.030, "enc_ar_r": 0.030,
           "imu_roll": 0.010, "imu_pitch": -0.015, "flex_ap": 0.0015, "flex_ar": 0.0010, "flex_hr": 0.0008}
assert len(PARAMS) == 30 and set(PLANTED) == set(PNAMES)


def mount_of(p):
    """the IMU mount rotation M = R_x(imu_roll) R_y(imu_pitch) as a matrix and as a wxyz quaternion q_x * q_y"""
    r, t = p["imu_roll"], p["imu_pitch"]
    Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    Ry = np.array([[math.cos(t), 0, math.sin(t)], [0, 1, 0], [-math.sin(t), 0, math.cos(t)]])
    qx = np.array([math.cos(r / 2), math.sin(r / 2), 0.0, 0.0])
    qy = np.array([math.cos(t / 2), 0.0, math.sin(t / 2), 0.0])
    return Rx @ Ry, qmul1(qx, qy)


def qmul1(a, b):
    """Hamilton product of two wxyz quaternions"""
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def cap_frac_of(bag):
    """the robot Bridge's TAU CAP fraction of this run ('tau cap 0.60x sim limits' in the tab's BridgeModule.log; 0.6 if absent)"""
    f = os.path.join(RECS, "tabs_" + bag[len("bag_"):], "BridgeModule.log")
    if os.path.exists(f):
        for line in open(f, errors="replace"):
            m = re.search(r"tau cap ([\d.]+)x sim limits", line)
            if m:
                return float(m.group(1))
    return 0.6


# ── the windows ───────────────────────────────────────────────────────────────────────────────────────────────────────────────
def stops_of(R):
    """times the user command drops to zero (a non-stand command followed by stand), from the 50 Hz cmd_applied stream"""
    import actuator_id as ai
    ph = np.array([ai.phase5(*c) for c in R["cmd"]])
    k = np.nonzero((ph[1:] == "stand") & (ph[:-1] != "stand"))[0] + 1
    return R["cmd_t"][k]


def stratum(R, stops, t0):
    import actuator_id as ai
    ph = ai.phase_at(R, t0 + np.linspace(1e-4, H, int(round(H / 0.1)) + 1))   # round 2: every 0.1 s (round 1: start, middle, end)
    if not np.all(ph == ph[0]):
        return None                                                   # a command change inside the window
    p0 = ph[0]
    if p0 != "stand":
        return p0
    last = stops[stops <= t0 + 1e-9]
    if len(last) and t0 + H <= last[-1] + STOP_S:
        return "stop"
    if len(last) and t0 < last[-1] + STOP_S:
        return None                                                   # straddles the end of a stop span
    return "stand"


def select(cands, rng):
    """per stratum: shuffle (fixed seed), take greedily while no chosen window of the same run is within MIN_GAP"""
    out = []
    for s in STRATA:
        C = cands[s]
        order = rng.permutation(len(C))
        took = []
        for i in order:
            tag, t0 = C[i]
            if any(tg == tag and abs(t0 - u) < MIN_GAP - 1e-9 for tg, u in took):
                continue
            took.append((tag, t0))
            if len(took) >= TARGET[s]:
                break
        out += [(tag, t0, s) for tag, t0 in sorted(took)]
    return out


def run_aux(tag):
    """everything per run the windows need: load_run (the robot on one clock), gains, cap, the leg-odometry base velocity"""
    import actuator_id as ai
    import replay_openloop as rol
    import replay_robot as rr
    import bag_read as br
    bag = RUN_BAGS[tag]
    R = ai.load_run(bag)
    D = ai.deploy(R["walk"])
    kp, kd = np.array(D["stiffness"][:27], float), np.array(D["damping"][:27], float)
    cap = cap_frac_of(bag)
    Rr = rr.load_robot(os.path.join(BAGS, bag))
    assert abs(Rr["align"]["t_switch"] - R["t_sw"]) < 1e-6, (tag, Rr["align"]["t_switch"], R["t_sw"])
    tk, Qk, _ = rr.robot_state(Rr, "legodo", hz=100.0, anchor=None)  # the IMU's own world frame (yaw as measured)
    tk = tk - R["ji_hop_ms"] / 1000.0                                  # recorder receive time -> getter stamp (as openloop_cmd)
    vk = np.gradient(Qk[:, 0:3], tk, axis=0)
    k5 = np.ones(5) / 5.0
    vk = np.stack([np.convolve(np.pad(vk[:, i], 2, mode="edge"), k5, mode="valid") for i in range(3)], axis=1)
    qi = R["quat"] * np.sign(np.sum(R["quat"] * R["quat"][0], axis=1))[:, None]
    roll, pitch = br.lean_of(R["quat"])
    B = R["B"]
    ff = "f32/BridgeModule/arm_tau_ff"
    ff_t, ff_v = B[ff + "_t"] - R["t_sw"], np.clip(B[ff][:, :14].astype(float), -rol.TAU_FF_CLIP, rol.TAU_FF_CLIP)
    return {"R": R, "kp": kp, "kd": kd, "cap": cap, "capw": cap * ai.TAU_LIM / kp[:13], "tk": tk, "vk": vk, "qi": qi,
            "roll": roll, "pitch": pitch, "ff_t": ff_t, "ff_v": ff_v}


def prep_window(A, t0):
    """the arrays one open-loop window needs (all on the robot's getter clock, s since the policy switch)"""
    import replay_openloop as rol
    import replay_robot as rr
    R = A["R"]
    t = R["t"]
    ip = lambda X, tt: np.array([np.interp(tt, t, X[:, j]) for j in range(X.shape[1])]).T
    q0, dq0 = ip(R["q"], np.array([t0]))[0], ip(R["dq"], np.array([t0]))[0]
    quat = ip(A["qi"], np.array([t0]))[0]
    quat /= np.linalg.norm(quat)                                       # the torso IMU's REPORTED attitude (mount removed in Plant.run)
    g = ip(R["gyro"], np.array([t0]))[0]                               # the gyro, in the reported IMU frame
    v0 = np.array([np.interp(t0, A["tk"], A["vk"][:, i]) for i in range(3)])
    # the Bridge setter rebuilt at the robot's 1 kHz from up to 3 s before t0, to the frame before t0
    ts = max(t0 - 3.0, float(R["tu"][0]))
    tg = np.arange(ts, t0 - DT + 1e-9, 0.001)
    Ug = rol.hold(R["tu"], R["U"], tg)
    cur = Ug[0].copy()
    step = rol.SLEW * 0.001
    CUR = np.empty_like(Ug)
    for n in range(len(tg)):
        cur += np.clip(Ug[n] - cur, -step, step)
        CUR[n] = cur
    tf = t0 - DT * np.arange(NHIST, 0, -1)                             # round 2: NFLEX more frames for the flex state at t0
    i = np.clip(np.searchsorted(tg, tf + 1e-9, side="right") - 1, 0, len(tg) - 1)
    hist = CUR[i].copy()
    qf = ip(R["q"], tf)
    hist[:, :13] = np.clip(hist[:, :13], qf[:, :13] - A["capw"], qf[:, :13] + A["capw"])
    dqf = ip(R["dq"], tf)
    tw = t0 + DT * np.arange(NSTEP + 1)
    Cq = rol.hold(R["tu"], R["U"], tw)
    # the setter's slew inside the window does not depend on the plant: precomputed (as Plant.run did it per step in round 1)
    cur = CUR[-1].copy()
    sl = rol.SLEW * DT
    CW = np.empty_like(Cq)
    for n in range(NSTEP + 1):
        cur += np.clip(Cq[n] - cur, -sl, sl)
        CW[n] = cur
    FF = rol.hold(A["ff_t"], A["ff_v"], tw).copy()
    age = tw - A["ff_t"][np.clip(np.searchsorted(A["ff_t"], tw, side="right") - 1, 0, len(A["ff_t"]) - 1)]
    FF[age > rol.TAU_FF_LAPSE] = 0.0
    th = t0 + np.array(HZN)
    ref = np.zeros((len(HZN), 15))
    ref[:, 0] = np.interp(th, t, A["roll"])
    ref[:, 1] = np.interp(th, t, A["pitch"])
    ref[:, 2:] = ip(R["q"][:, :13], th)
    return {"q0": q0, "dq0": dq0, "imuq": quat, "gyro": g, "v0": v0, "hist": hist, "qpre": qf[NPRE:, :12], "dqpre": dqf[NPRE:, :12],
            "CW": CW.astype(np.float32), "FF": FF.astype(np.float32), "ref": ref, "kp": A["kp"], "kd": A["kd"], "capw": A["capw"],
            "cap": A["cap"], "rp0": np.array([np.interp(t0, t, A["roll"]), np.interp(t0, t, A["pitch"])])}


def wfile(name, ext):
    """round 2's window files (round 1's windows_{train,held} are kept)"""
    return os.path.join(OUT, f"windows_{WTAG}_{name}.{ext}")


def windows_cmd(args):
    os.makedirs(OUT, exist_ok=True)
    rng = np.random.default_rng(SEED)
    for name, runs in (("train", TRAIN), ("held", HELD)):
        cands = {s: [] for s in STRATA}
        aux = {}
        for tag in runs:
            A = aux[tag] = run_aux(tag)
            R = A["R"]
            st = stops_of(R)
            for t0 in np.round(np.arange(math.ceil(R["t_a"] / GRID) * GRID, R["t_b"] - H - 0.01, GRID), 3):
                s = stratum(R, st, float(t0))
                if s:
                    cands[s].append((tag, float(t0)))
            print(f"[{name}] {tag}: cap {A['cap']:.2f}, walk {R['walk']}, t {R['t_a']:.1f}..{R['t_b']:.1f} s, stops {len(st)}", flush=True)
        print(f"[{name}] candidates: " + ", ".join(f"{s} {len(cands[s])}" for s in STRATA))
        W = select(cands, rng)
        data = {k: [] for k in ("q0", "dq0", "imuq", "gyro", "v0", "hist", "qpre", "dqpre", "CW", "FF", "ref", "kp", "kd", "capw", "cap", "rp0")}
        for tag, t0, s in W:
            P = prep_window(aux[tag], t0)
            for k in data:
                data[k].append(P[k])
        np.savez_compressed(wfile(name, "npz"), **{k: np.array(v) for k, v in data.items()})
        meta = {"set": name, "runs": runs, "bags": {r: RUN_BAGS[r] for r in runs}, "cap": {r: aux[r]["cap"] for r in runs},
                "seed": SEED, "H": H, "horizons": HZN, "grid_s": GRID, "min_gap_s": MIN_GAP, "stop_s": STOP_S, "target": TARGET,
                "candidates": {s: len(cands[s]) for s in STRATA},
                "windows": [{"run": tag, "t0": t0, "stratum": s} for tag, t0, s in W]}
        json.dump(meta, open(wfile(name, "json"), "w"), indent=0)
        cnt = {s: sum(1 for w in W if w[2] == s) for s in STRATA}
        walk = sum(v for s, v in cnt.items() if s != "stand")
        print(f"[{name}] {len(W)} windows: " + ", ".join(f"{s} {cnt[s]}" for s in STRATA) + f" | walking or stopping {100 * walk / len(W):.0f} %")
        per_run = {r: sum(1 for w in W if w[0] == r) for r in runs}
        print(f"[{name}] per run: {per_run}")


# ── the parameterised open-loop plant ─────────────────────────────────────────────────────────────────────────────────────────
class Plant:
    def __init__(self, scene=SCENE):
        import mujoco
        self.mj = mujoco
        m = self.m = mujoco.MjModel.from_xml_path(scene)
        m.opt.timestep = DT
        self.d = mujoco.MjData(m)
        assert m.nq == 34 and m.nv == 33 and m.nu == 27
        self.legs = np.arange(6, 18)
        self.fr0, self.dm0, self.ar0 = m.dof_frictionloss.copy(), m.dof_damping.copy(), m.dof_armature.copy()
        bid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
        self.torso = bid("torso_link")
        self.ipos0 = m.body_ipos[self.torso].copy()
        floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "floor")
        self.fbody = [bid("left_ankle_roll_link"), bid("right_ankle_roll_link")]
        feet = [g for g in range(m.ngeom) if m.geom_bodyid[g] in self.fbody and m.geom_contype[g] != 0]
        assert len(feet) == 2, feet
        self.cg = np.array([floor] + feet)
        self.gf0, self.gs0 = m.geom_friction[self.cg].copy(), m.geom_solref[self.cg].copy()
        self.cr = np.abs(m.actuator_ctrlrange[:, 1]).copy()
        self.slew = None
        self.soles = []                                                # the sole points (body frame), as replay_robot.Kin
        for g in feet:
            mid = m.geom_dataid[g]
            V = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
            Rg = np.zeros(9)
            mujoco.mju_quat2Mat(Rg, m.geom_quat[g])
            Vb = m.geom_pos[g] + V @ Rg.reshape(3, 3).T
            self.soles.append(Vb[Vb[:, 2] < Vb[:, 2].min() + 0.005])
        self.apply(STOCK)

    def apply(self, p):
        """set the model to the parameter vector p (dict); everything not in p stays stock"""
        m = self.m
        p = {**STOCK, **p}
        self.p = p
        r = math.sqrt(p["lr_ratio"])
        side = np.array([r] * 6 + [1.0 / r] * 6)
        F = np.zeros(12)
        E = np.zeros(12)
        for j in range(12):
            jj = j % 6
            g = 0 if jj in (0, 1, 2) else (1 if jj == 3 else 2)
            F[j] = (p["fric_hip"], p["fric_knee"], p["fric_ankle"])[g]
            E[j] = p["loss_hip"] if g == 0 else p["loss_ka"]
        m.dof_frictionloss[:] = self.fr0
        m.dof_damping[:] = self.dm0
        m.dof_armature[:] = self.ar0
        m.dof_frictionloss[self.legs] = F * side
        m.dof_damping[self.legs] = self.dm0[self.legs] * p["damp_scale"]
        m.dof_armature[self.legs] = self.ar0[self.legs] * p["arm_scale"]
        self.eff = E * side
        m.body_ipos[self.torso] = self.ipos0 + np.array([p["com_x"], p["com_y"], 0.0])
        m.geom_friction[self.cg] = self.gf0
        m.geom_friction[self.cg, 0] = p["foot_mu"]
        m.geom_solref[self.cg] = self.gs0
        m.geom_solref[self.cg, 0] = p["contact_tc"]
        m.geom_solref[self.cg, 1] = 1.0
        self.off = np.zeros(27)                                        # encoder zero offsets: reported = true + off (+ flex)
        self.off[:12] = [p[k] for k in ENC]
        self.kflex = np.zeros(27)                                      # unseen flex k (rad / Nm) per motor, SIM_FLEX
        for k, (il, ir) in FLEX_IDX.items():
            self.kflex[il] = self.kflex[ir] = p[k]
        self.flex_on = bool(np.any(self.kflex != 0.0))
        self.M, self.qM = mount_of(p)                                  # IMU mount: R_reported = R_true M
        self.qMc = self.qM * np.array([1.0, -1.0, -1.0, -1.0])        # its conjugate (the mount removed: q_true = q_rep * conj(qM))
        D = p["delay_ms"] / (DT * 1000.0)                              # delay in frames, fractional
        self.dlo, self.da = int(math.floor(D)), D - math.floor(D)
        if self.dlo >= NPRE:
            self.dlo, self.da = NPRE - 1, 1.0
        self.pen = None

    def zlow(self):
        d = self.d
        return min(float((d.xpos[b] + P @ d.xmat[b].reshape(3, 3).T)[:, 2].min()) for b, P in zip(self.fbody, self.soles))

    def settle_pen(self, q_stand):
        """the static contact penetration of THIS plant: an upright stand at q_stand, joints held stiffly, 1 s; the depth of the lowest
        sole point at the end (the open-loop windows start with it below the floor, as replay_openloop's --pen)"""
        mj, m, d = self.mj, self.m, self.d
        mj.mj_resetData(m, d)
        d.qpos[0:3] = (ANCHOR_XY[0], ANCHOR_XY[1], 1.0)
        d.qpos[3:7] = (1.0, 0.0, 0.0, 0.0)
        d.qpos[7:34] = q_stand
        mj.mj_kinematics(m, d)
        d.qpos[2] = 1.0 - self.zlow()
        mj.mj_forward(m, d)
        kp = np.where(np.arange(27) < 13, 3000.0, 500.0)
        kd = np.where(np.arange(27) < 13, 60.0, 5.0)
        zs = []
        for n in range(500):
            d.ctrl[:] = np.clip(kp * (q_stand - d.qpos[7:34]) - kd * d.qvel[6:33], -self.cr, self.cr)
            mj.mj_step(m, d)
            # a VERTICAL settle: the pelvis kept upright and in place (a free stand on rigid feet rocks and tips over in ~1 s)
            d.qpos[0:2] = ANCHOR_XY
            d.qpos[3:7] = (1.0, 0.0, 0.0, 0.0)
            d.qvel[0:2] = 0.0
            d.qvel[3:6] = 0.0
            if n >= 400:
                mj.mj_kinematics(m, d)
                zs.append(self.zlow())
        self.pen = max(0.0, -float(np.mean(zs)))
        return self.pen

    def run(self, W, idx, nh=None):
        """the windows idx of the window set W -> Y[len(idx), len(HZN), 15]: the sim's IMU roll / pitch (deg, of the REPORTED frame,
        i.e. with the mount rotation) and reported q[:13] at the horizons; S[len(idx), len(HZN)] the state at each horizon: 0 ok,
        1 fallen (FALL_TILT / FALL_DZ; the window is stopped there), 2 blown up, 3 not simulated (beyond the first nh horizons);
        T the torso tilt from vertical (deg). Y is NaN where S != 0."""
        mj, m, d = self.mj, self.m, self.d
        nh = len(HZN) if nh is None else nh
        hid = HIDX[:nh]
        off, eff, cr, kf, fon = self.off, self.eff, self.cr, self.kflex, self.flex_on
        lo, a = self.dlo, self.da
        M, qMc = self.M, self.qMc
        c_fall = math.cos(math.radians(FALL_TILT))
        Y = np.full((len(idx), len(HZN), 15), np.nan)
        S = np.full((len(idx), len(HZN)), 3, np.int8)
        T = np.full((len(idx), len(HZN)), np.nan)
        buf = np.empty((NHIST + NSTEP + 1, 27))
        tx = self.torso
        ft = np.zeros(27)
        for k, w in enumerate(idx):
            hist, kp, kd = W["hist"][w], W["kp"][w], W["kd"][w]
            buf[:NHIST] = hist
            # the flex state at t0 (r2s SIM_FLEX): the robot's own PD torque over the NFLEX frames before t0 (its reported q, the wire
            # delayed by L, the gear loss), low-passed as the sim copy does; reported q0 = true q0 + o + k tau_lp
            ft[:] = 0.0
            if fon:
                i0 = NPRE + np.arange(NFLEX)
                wq = (1.0 - a) * hist[i0 - lo, :12] + a * hist[i0 - lo - 1, :12]
                dqp = W["dqpre"][w]
                tp = kp[:12] * (wq - W["qpre"][w]) - kd[:12] * dqp
                tp -= eff * np.abs(tp) * np.tanh(dqp / 0.05)
                ft[:12] = FLEX_LPW @ tp
            fo = kf * ft
            qt0 = W["q0"][w] - off - fo                                 # TRUE joint angles at t0
            # base attitude: the measured torso IMU attitude with the mount removed (R_true = R_rep M^T), then torso -> pelvis by the
            # true waist angle; the gyro (reported frame) -> torso frame (omega = M g) -> pelvis frame minus the waist rate
            qtor = qmul1(W["imuq"][w], qMc)
            hw = -0.5 * qt0[12]
            pel = qmul1(qtor, np.array([math.cos(hw), 0.0, 0.0, math.sin(hw)]))
            g = M @ W["gyro"][w]
            dq0 = W["dq0"][w]
            c, s = math.cos(qt0[12]), math.sin(qt0[12])
            mj.mj_resetData(m, d)
            d.qpos[0:3] = (ANCHOR_XY[0], ANCHOR_XY[1], 1.0)                # far from the scene's desk (replay_openloop's anchor)
            d.qpos[3:7] = pel / np.linalg.norm(pel)
            d.qpos[7:34] = qt0
            mj.mj_kinematics(m, d)
            d.qpos[2] = 1.0 - self.zlow() - self.pen
            z0 = float(d.qpos[2])
            d.qvel[0:3] = W["v0"][w]
            d.qvel[3:6] = (c * g[0] - s * g[1], s * g[0] + c * g[1], g[2] - dq0[12])
            d.qvel[6:33] = dq0
            mj.mj_forward(m, d)
            CW, FF, cw = W["CW"][w], W["FF"][w], W["capw"][w]
            kh = 0
            for n in range(hid[-1] + 1):
                qr = d.qpos[7:34] + off
                if fon:
                    qr += fo
                dq = d.qvel[6:33]
                wire = buf[NHIST + n]
                wire[:] = CW[n]
                wire[:13] = np.clip(wire[:13], qr[:13] - cw, qr[:13] + cw)
                i = NHIST + n - lo
                wq = (1.0 - a) * buf[i] + a * buf[i - 1]
                tau = kp * (wq - qr) - kd * dq
                tau[13:] += FF[n]
                tau[:12] -= eff * np.abs(tau[:12]) * np.tanh(dq[:12] / 0.05)
                if fon:
                    ft += FLEX_A * (tau - ft)                               # after the PD, as the sim copy: used from the next frame
                    fo = kf * ft
                d.ctrl[:] = np.clip(tau, -cr, cr)
                xm = d.xmat[tx]
                if n == hid[kh]:
                    r2 = xm[6:9] @ M                                        # row 2 of R_rep = R_torso M (the reported frame)
                    Y[k, kh, 0] = math.degrees(math.asin(max(-1.0, min(1.0, r2[1]))))      # roll = asin(-g_b,y), g_b = -R[2, :]
                    Y[k, kh, 1] = math.degrees(math.asin(max(-1.0, min(1.0, -r2[0]))))     # pitch = asin(g_b,x)
                    Y[k, kh, 2:] = qr[:13]
                    T[k, kh] = math.degrees(math.acos(max(-1.0, min(1.0, xm[8]))))
                    S[k, kh] = 0
                    kh += 1
                    if kh == nh:
                        break
                if n % 5 == 0 and (xm[8] < c_fall or d.qpos[2] < z0 - FALL_DZ):
                    S[k, kh:nh] = 1                                          # fallen: the rest of this window is not simulated
                    break
                mj.mj_step(m, d)
                if not np.isfinite(d.qacc[0]):
                    S[k, kh:nh] = 2
                    break
            bad = S[k] != 0
            Y[k, bad] = np.nan
            if not np.all(np.isfinite(Y[k, ~bad])):
                S[k, ~bad & ~np.all(np.isfinite(Y[k]), axis=1)] = 2
                Y[k, S[k] != 0] = np.nan
        return Y, S, T


# ── the worker pool ───────────────────────────────────────────────────────────────────────────────────────────────────────────
_G = {}
_W = {}                          # the window sets, loaded in the parent BEFORE the fork (the workers share the pages)


def load_sets(sets):
    for s in sets:
        if s not in _W:
            W = dict(np.load(wfile(s, "npz")))
            for k in ("CW", "FF"):
                W[k] = W[k].astype(np.float64)
            _W[s] = W
    return _W


def _init(q_stand, nice):
    try:
        os.nice(nice)
    except OSError:
        pass
    _G["plant"] = Plant()
    _G["q_stand"] = q_stand
    _G["pen"] = _G["plant"].settle_pen(q_stand)


def _eval(task):
    """(set, params, idx or None, nh or None) -> (Y, S, T, pen, wall s)"""
    s, p, idx, nh = task
    w0 = time.time()
    P = _G["plant"]
    P.apply(p)
    P.pen = _G["pen"]                 # the STOCK plant's static penetration for every trial (a per-trial settle is noisy at +-0.5 mm)
    W = _W[s]
    idx = np.arange(len(W["q0"])) if idx is None else np.asarray(idx)
    Y, S, T = P.run(W, idx, nh)
    return Y.astype(np.float32), S, T.astype(np.float32), P.pen, time.time() - w0


def make_pool(n, sets=("train", "held")):
    import multiprocessing as mp
    load_sets(sorted(set(sets) | {"train"}))
    st = strata_of("train") == "stand"
    q_stand = np.median(_W["train"]["q0"][st], axis=0)                 # the stand pose of the penetration settle
    return mp.get_context("fork").Pool(n, initializer=_init, initargs=(q_stand, 10))


def strata_of(name):
    return np.array([w["stratum"] for w in json.load(open(wfile(name, "json")))["windows"]])


def runs_of(name):
    return np.array([w["run"] for w in json.load(open(wfile(name, "json")))["windows"]])


NAN_PEN = 25.0                   # a window whose sim fell or blew up costs (5 stock rms)^2 per entry from then on; any squared
                                 # normalised error is capped at the same 25 (round 2: a diverging window cannot weigh more than a fall)


def nh_of(hmax):
    """the number of scoring horizons up to hmax (s)"""
    return sum(1 for h in HZN if h <= hmax + 1e-9)


def sqerr(Y, ref, scale):
    """((sim - robot) / s)^2 capped at NAN_PEN; NAN_PEN where the sim fell / blew up; 0 where the reference itself is missing (a
    synthetic self-test 'robot' that fell)"""
    with np.errstate(invalid="ignore"):
        E = (Y - ref) / scale[None]
        Q = np.where(np.isfinite(E), np.minimum(E * E, NAN_PEN), NAN_PEN)
    return np.where(np.isfinite(ref), Q, 0.0)


def objective(Y, ref, scale, sel=None, nh=None):
    """J = mean over windows / horizons (the first nh) / components of the capped ((sim - robot) / s)^2"""
    Q = sqerr(Y, ref, scale)[:, :nh]
    if sel is not None:
        Q = Q[sel]
    return float(Q.mean())


def per_comp(Y, ref, scale, sel=None, nh=None):
    Q = sqerr(Y, ref, scale)[:, :nh]
    if sel is not None:
        Q = Q[sel]
    return Q.mean(axis=(0, 1))


def per_hzn(Y, ref, scale, sel=None):
    Q = sqerr(Y, ref, scale)
    if sel is not None:
        Q = Q[sel]
    return Q.mean(axis=(0, 2))


def rms_scale(Y, ref):
    """the stock model's rms error per horizon and component over the windows whose sim had not fallen (the objective's normaliser)"""
    with np.errstate(invalid="ignore"), __import__("warnings").catch_warnings():
        __import__("warnings").simplefilter("ignore", RuntimeWarning)
        E = Y - ref
        s = np.sqrt(np.nanmean(E * E, axis=0))
    return np.where(np.isfinite(s) & (s > 0), s, 1.0)


# ── the optimiser ─────────────────────────────────────────────────────────────────────────────────────────────────────────────
def distributions():
    import optuna
    return {n: optuna.distributions.FloatDistribution(lo, hi, log=lg) for n, lo, hi, st, lg, *_ in PARAMS}


def run_cma(pool, name, ref, scale, gens, pop, tag, fixed=None, x0=None, seed=SEED, nh=None, log_every=5):
    """CMA-ES (Optuna CmaEsSampler, search space normalised to [0, 1], sigma0 1/6, popsize pop) on the window set `name` against
    `ref`, the first nh horizons; trial 0 = the stock vector (enqueued). fixed = params held at a value (not searched). -> study, rec"""
    import optuna
    optuna.logging.set_verbosity(optuna.logging.WARNING)
    db = os.path.join(OUT, f"study_{tag}.db")
    if os.path.exists(db):
        os.remove(db)
    fixed = fixed or {}
    dists = {k: v for k, v in distributions().items() if k not in fixed}
    sampler = optuna.samplers.CmaEsSampler(seed=seed, popsize=pop, x0=x0)
    study = optuna.create_study(study_name=tag, storage=f"sqlite:///{db}", sampler=sampler, direction="minimize")
    strata = strata_of(name)
    rec = []
    w_all = time.time()

    def tell(trials):
        tasks = [(name, {**t.params, **fixed}, None, nh) for t in trials]
        for t, (Y, S, T, pen, wall) in zip(trials, pool.imap(_eval, tasks)):
            J = objective(Y, ref, scale, nh=nh)
            bad = int((S[:, :nh] != 0).any(axis=1).sum())
            t.set_user_attr("nan_windows", bad)
            t.set_user_attr("J_strata", {s: objective(Y, ref, scale, strata == s, nh) for s in STRATA})
            study.tell(t, J)
            rec.append({"n": t.number, "J": J, "Jh": per_hzn(Y, ref, scale)[:nh].tolist(), "params": {**t.params, **fixed},
                        "fell": bad, "wall": wall})
    study.enqueue_trial({k: STOCK[k] for k in dists})
    tell([study.ask(dists)])
    print(f"{time.strftime('%H:%M:%S')} [{tag}] trial 0 (stock) J {rec[0]['J']:.4f}, {rec[0]['wall']:.1f} s per trial", flush=True)
    for g in range(gens):
        tell([study.ask(dists) for _ in range(pop)])
        best = min(rec, key=lambda r: r["J"])
        if g % log_every == log_every - 1 or g == gens - 1:
            print(f"{time.strftime('%H:%M:%S')} [{tag}] gen {g + 1}/{gens}: {len(rec)} trials, best J {best['J']:.4f} (trial {best['n']}, "
                  f"fell {best['fell']}), this gen median {np.median([r['J'] for r in rec[-pop:]]):.4f}, {time.time() - w_all:.0f} s", flush=True)
    return study, rec


def spread(rec, frac=0.02, n_min=20):
    """the parameters' spread over the best few percent of trials: median, p10, p90"""
    srt = sorted(rec, key=lambda r: r["J"])
    top = srt[:max(n_min, int(len(srt) * frac))]
    out = {}
    for k in PNAMES:
        v = np.array([r["params"][k] for r in top])
        out[k] = {"median": float(np.median(v)), "p10": float(np.percentile(v, 10)), "p90": float(np.percentile(v, 90))}
    return out, len(top), float(top[-1]["J"])


def cma_sigma(study, names):
    """the final CMA-ES step size x sqrt(diag C) per searched parameter, in units of the parameter's range (Optuna's normalised [0, 1]
    space; its search space is ordered by parameter NAME) -> {name: sigma}"""
    import pickle
    for t in reversed(study.get_trials(deepcopy=False)):
        ks = [k for k in t.system_attrs if k.startswith("cma:optimizer:")]
        if not ks:
            continue
        s = "".join(t.system_attrs[f"cma:optimizer:{i}"] for i in range(len(ks)))
        try:
            opt = pickle.loads(bytes.fromhex(s))
            sd = opt._sigma * np.sqrt(np.diag(opt._C))
            return {k: float(v) for k, v in zip(sorted(names), sd)}
        except Exception as e:
            print(f"[cma_sigma] {e!r}")
            return None
    return None


def to_unit(k, v):
    lo, hi, lg = next((p[1], p[2], p[4]) for p in PARAMS if p[0] == k)
    return (math.log(v / lo) / math.log(hi / lo)) if lg else (v - lo) / (hi - lo)


def from_unit(k, u):
    lo, hi, lg = next((p[1], p[2], p[4]) for p in PARAMS if p[0] == k)
    return lo * (hi / lo) ** u if lg else lo + u * (hi - lo)


def rng_of(k):
    lo, hi = next((p[1], p[2]) for p in PARAMS if p[0] == k)
    return hi - lo


# ── identifiability: the Gauss-Newton curvature of J (round 2) ────────────────────────────────────────────────────────────────
# Physically meaningful combinations (name, {param: coefficient}); a combination c = sum a_i x_i in the parameters' own units.
# Signs: roll (about x, + = right side down) and pitch (about y, + = forward) of the torso and the joint angles of the pitch / roll
# axes all add along a leg, so the foot's attitude relative to the world, as the window starts it, moves with
# imu + the chain's offsets (the "closure" sums below; their exact sign / weights are checked by the eigenvectors, not assumed).
COMBOS = [(f"{j}: L - R", {f"enc_{j}_l": 1.0, f"enc_{j}_r": -1.0}) for j in ("hy", "hp", "hr", "kn", "ap", "ar")] + \
         [(f"{j}: (L + R) / 2", {f"enc_{j}_l": 0.5, f"enc_{j}_r": 0.5}) for j in ("hy", "hp", "hr", "kn", "ap", "ar")] + [
    ("pitch chain L: hp + kn + ap", {"enc_hp_l": 1, "enc_kn_l": 1, "enc_ap_l": 1}),
    ("pitch chain R: hp + kn + ap", {"enc_hp_r": 1, "enc_kn_r": 1, "enc_ap_r": 1}),
    ("pitch chain L - R", {"enc_hp_l": 1, "enc_kn_l": 1, "enc_ap_l": 1, "enc_hp_r": -1, "enc_kn_r": -1, "enc_ap_r": -1}),
    ("roll chain L: hr + ar", {"enc_hr_l": 1, "enc_ar_l": 1}),
    ("roll chain R: hr + ar", {"enc_hr_r": 1, "enc_ar_r": 1}),
    ("roll chain L - R", {"enc_hr_l": 1, "enc_ar_l": 1, "enc_hr_r": -1, "enc_ar_r": -1}),
    ("sagittal closure: imu_pitch + mean pitch chain", {"imu_pitch": 1, "enc_hp_l": .5, "enc_kn_l": .5, "enc_ap_l": .5, "enc_hp_r": .5, "enc_kn_r": .5, "enc_ap_r": .5}),
    ("sagittal closure: imu_pitch - mean pitch chain", {"imu_pitch": 1, "enc_hp_l": -.5, "enc_kn_l": -.5, "enc_ap_l": -.5, "enc_hp_r": -.5, "enc_kn_r": -.5, "enc_ap_r": -.5}),
    ("frontal closure: imu_roll + mean roll chain", {"imu_roll": 1, "enc_hr_l": .5, "enc_ar_l": .5, "enc_hr_r": .5, "enc_ar_r": .5}),
    ("frontal closure: imu_roll - mean roll chain", {"imu_roll": 1, "enc_hr_l": -.5, "enc_ar_l": -.5, "enc_hr_r": -.5, "enc_ar_r": -.5}),
]
RIDGE = 1e-4                     # added to the curvature in unit coordinates (J rise 3e-6 at a quarter of the range): a direction the
                                 # windows do not see at all gets a huge, not an infinite, half-width


def gn_hessian(pool, name, p0, ref, scale, nh, h=0.04):
    """the Gauss-Newton Hessian of J at p0 in unit coordinates (each parameter's range = 1): central differences of the residual vector
    r = clip((sim - robot) / s, -5, 5) over the windows x the first nh horizons x 15 components, H = 2 / N Jr^T Jr (J = mean r^2), the
    entries where any of the 2 x 30 + 1 sims fell / blew up left out of Jr (but counted in N). Also the J of each +-h sim."""
    p0 = {**STOCK, **p0}
    tasks, du = [(name, p0, None, nh)], []
    for k in PNAMES:
        u = to_unit(k, p0[k])
        up, dn = min(1.0, u + h), max(0.0, u - h)
        du.append(up - dn)
        tasks += [(name, {**p0, k: from_unit(k, up)}, None, nh), (name, {**p0, k: from_unit(k, dn)}, None, nh)]
    res = pool.map(_eval, tasks)
    def resid(Y):
        with np.errstate(invalid="ignore"):
            E = ((Y - ref) / scale[None])[:, :nh]
        return np.clip(E, -5, 5).reshape(-1)
    R0 = resid(res[0][0])
    Rs = [resid(r[0]) for r in res]
    ok = np.all([np.isfinite(r) for r in Rs], axis=0)
    N = R0.size
    Jr = np.stack([(Rs[1 + 2 * i] - Rs[2 + 2 * i])[ok] / du[i] for i in range(len(PNAMES))], axis=1)
    Hm = 2.0 / N * Jr.T @ Jr
    gr = 2.0 / N * Jr.T @ R0[ok]
    Jpm = [(objective(res[1 + 2 * i][0], ref, scale, nh=nh), objective(res[2 + 2 * i][0], ref, scale, nh=nh)) for i in range(len(PNAMES))]
    return {"H": Hm, "grad": gr, "J0": objective(res[0][0], ref, scale, nh=nh), "J_pm": Jpm, "du": du, "ok_frac": float(ok.mean()), "h": h}


def identifiability(G, p0, thresh=0.01, frac=0.25):
    """from the GN Hessian (unit coordinates): per parameter the J+0.01 half-width with the others FIXED (a 1-D profile) and with the
    others RE-OPTIMISED (the profile-likelihood analogue), both as a fraction of the range; per combination the re-optimised
    half-width in its own units; the eigen-directions. Determined (individually) = the re-optimised half-width <= frac of the range."""
    Hm = np.asarray(G["H"])
    n = len(PNAMES)
    Hr = Hm + RIDGE * np.eye(n)
    Hi = np.linalg.inv(Hr)
    rng = np.array([rng_of(k) for k in PNAMES])
    out = {"params": {}, "combos": {}, "eig": []}
    for i, k in enumerate(PNAMES):
        hw_fix = math.sqrt(2 * thresh / max(Hr[i, i], 1e-300))
        hw_opt = math.sqrt(2 * thresh * Hi[i, i])
        out["params"][k] = {"hw_fixed_frac": hw_fix, "hw_reopt_frac": hw_opt, "hw_reopt": hw_opt * rng[i],
                            "determined_1d": hw_fix <= frac, "determined": hw_opt <= frac}
    for name, co in COMBOS:
        a = np.array([co.get(k, 0.0) * rng[i] for i, k in enumerate(PNAMES)])   # d c / d u_i
        hw = math.sqrt(2 * thresh * float(a @ Hi @ a))
        ref_rng = max(rng_of(k) * abs(v) for k, v in co.items())             # a quarter of the largest member's (weighted) range
        val = sum(v * p0.get(k, STOCK[k]) for k, v in co.items())
        out["combos"][name] = {"value": val, "hw_reopt": hw, "quarter_member_range": frac * ref_rng, "determined": hw <= frac * ref_rng}
    lam, V = np.linalg.eigh(Hm)
    for j in range(n):
        v = V[:, j]
        top = np.argsort(-np.abs(v))[:6]
        out["eig"].append({"lambda": float(lam[j]), "hw_frac": math.sqrt(2 * thresh / max(lam[j], 1e-300)),
                           "vector": {PNAMES[t]: float(v[t]) for t in top if abs(v[t]) >= 0.15}})
    return out


def print_ident(I, title):
    print(f"\n## {title}: per parameter, the J+0.01 half-width as a fraction of its range (others fixed / others re-optimised)")
    for k, r in I["params"].items():
        print(f"  {k:11s} fixed {r['hw_fixed_frac']:.3f}  re-opt {r['hw_reopt_frac']:.3f} ({r['hw_reopt']:.3g})  "
              f"{'DETERMINED' if r['determined'] else ('1-D only' if r['determined_1d'] else 'not determined')}")
    print("  combinations (value, re-optimised J+0.01 half-width, a quarter of the member range, determined):")
    for k, r in I["combos"].items():
        print(f"    {k:48s} {r['value']:+.4f}  hw {r['hw_reopt']:.4f}  vs {r['quarter_member_range']:.4f}  {'yes' if r['determined'] else 'no'}")
    print("  the 8 sloppiest eigen-directions (unit coordinates): lambda, J+0.01 half-width (fraction of range), loadings >= 0.15")
    for e in I["eig"][:8]:
        print(f"    {e['lambda']:.3g}  hw {e['hw_frac']:.3f}  " + ", ".join(f"{k} {v:+.2f}" for k, v in e["vector"].items()))


def selftest_cmd(args):
    """planted parameters -> a synthetic 'robot' (the open-loop sim itself, same windows, same commands) -> the same fit; plus the GN
    identifiability at the planted point on the clean synthetic data (= the window design's Fisher information)"""
    pool = make_pool(args.workers, ("train",))
    w0 = time.time()
    nh = nh_of(args.hmax)
    Wt = _W["train"]
    (Ysyn, Ssyn, _, pen_syn, _), (Ystock, _, _, _, _) = pool.map(_eval, [("train", PLANTED, None, None), ("train", STOCK, None, None)])
    fout = os.path.join(OUT, f"selftest_{WTAG}.json")
    out = json.load(open(fout)) if os.path.exists(fout) else {}
    out.update({"planted": PLANTED, "hmax": args.hmax, "synthetic_fell_windows": int((Ssyn[:, :nh] != 0).any(axis=1).sum())})
    for mode in args.modes.split(","):
        ref = Ysyn.astype(np.float64).copy()
        if mode == "noise":
            # model error stand-in: iid Gaussian noise at 50 % of the stock-vs-ROBOT rms error per horizon / component
            s_rob = rms_scale(Ystock, Wt["ref"])
            ref = ref + np.random.default_rng(SEED + 1).normal(0.0, 0.5, ref.shape) * s_rob[None]
        scale = rms_scale(Ystock, ref)
        if mode == "clean" and not args.no_gn:
            G = gn_hessian(pool, "train", PLANTED, ref, scale, len(HZN))       # the design's information at ALL six horizons
            I = identifiability(G, PLANTED)
            out["gn_planted"] = {"ident": I, "H": G["H"].tolist(), "J0": G["J0"], "ok_frac": G["ok_frac"]}
            print_ident(I, "self-test: GN identifiability at the PLANTED point, clean synthetic data")
            json.dump(out, open(fout, "w"), indent=1)
        study, rec = run_cma(pool, "train", ref, scale, args.gens, args.pop, f"selftest_{WTAG}_{mode}", nh=nh)
        best = min(rec, key=lambda r: r["J"])
        sp, ntop, jtop = spread(rec)
        sig = cma_sigma(study, PNAMES)
        J_planted = objective(Ysyn, ref, scale, nh=nh)
        tab = {}
        for i, k in enumerate(PNAMES):
            err_u = abs(to_unit(k, best["params"][k]) - to_unit(k, PLANTED[k]))
            spr_u = abs(to_unit(k, sp[k]["p90"]) - to_unit(k, sp[k]["p10"]))
            tab[k] = {"planted": PLANTED[k], "best": best["params"][k], "top_median": sp[k]["median"], "top_p10": sp[k]["p10"],
                      "top_p90": sp[k]["p90"], "err_frac_range": err_u, "spread_frac_range": spr_u,
                      "cma_sigma_frac": (sig or {}).get(k),
                      "recovered": bool(err_u <= 0.10 and spr_u <= 0.20)}
        combos = {}
        for name, co in COMBOS:
            v_b = sum(c * best["params"][k] for k, c in co.items())
            v_p = sum(c * PLANTED[k] for k, c in co.items())
            q = max(rng_of(k) * abs(c) for k, c in co.items())
            combos[name] = {"planted": v_p, "best": v_b, "err_frac_member_range": abs(v_b - v_p) / q}
        out[mode] = {"best_J": best["J"], "J_planted": J_planted, "n_trials": len(rec), "top_n": ntop, "top_J_max": jtop, "table": tab,
                     "combos": combos, "best_params": best["params"], "wall_s": time.time() - w0}
        json.dump(out, open(fout, "w"), indent=1)
        print(f"\n## self-test ({mode}): best J {best['J']:.4f} (planted vector {J_planted:.4f}), {len(rec)} trials, top {ntop}")
        print("| parameter | planted | best | top median [p10, p90] | error / range | spread / range | recovered |")
        print("|---|---|---|---|---|---|---|")
        for k, r in tab.items():
            print(f"| {k} | {r['planted']:.4g} | {r['best']:.4g} | {r['top_median']:.4g} [{r['top_p10']:.4g}, {r['top_p90']:.4g}] | "
                  f"{r['err_frac_range']:.3f} | {r['spread_frac_range']:.3f} | {'yes' if r['recovered'] else 'NO'} |", flush=True)
        print("combinations: " + "; ".join(f"{k} {v['planted']:+.4f} -> {v['best']:+.4f} ({v['err_frac_member_range']:.3f})" for k, v in combos.items()))
    pool.close()
    print(f"[selftest] {time.time() - w0:.0f} s wall")


def fit_cmd(args):
    pool = make_pool(args.workers, ("train",))
    w0 = time.time()
    nh = nh_of(args.hmax)
    ref = _W["train"]["ref"]
    Ystock, _, _, pen, _ = pool.apply(_eval, (("train", STOCK, None, None),))
    scale = rms_scale(Ystock, ref)                                     # all six horizons (stock, train windows)
    fixed = json.loads(args.fixed) if args.fixed else {}
    x0 = {k: STOCK[k] for k in PNAMES if k not in fixed} if args.x0 == "stock" else None    # None = the centre of the box
    study, rec = run_cma(pool, "train", ref, scale, args.gens, args.pop, args.tag, fixed=fixed, x0=x0, seed=args.seed, nh=nh)
    best = min(rec, key=lambda r: r["J"])
    sp, ntop, jtop = spread(rec)
    sig = cma_sigma(study, [k for k in PNAMES if k not in fixed])
    res = {"tag": args.tag, "round": 2, "hmax": args.hmax, "horizons": list(HZN[:nh]), "fixed": fixed, "seed": args.seed, "x0": args.x0,
           "scale": scale.tolist(), "stock_pen_mm": pen * 1e3, "n_trials": len(rec), "pop": args.pop, "gens": args.gens, "best": best,
           "top_n": ntop, "top_J_max": jtop, "spread": sp, "cma_sigma_frac": sig, "wall_s": time.time() - w0,
           "trials": [{"n": r["n"], "J": r["J"], "params": r["params"]} for r in rec]}
    json.dump(res, open(os.path.join(OUT, f"fit_{args.tag}.json"), "w"), indent=1)
    print(f"\n## fit {args.tag}: best J {best['J']:.4f} (trial {best['n']}) of {len(rec)} trials, {time.time() - w0:.0f} s wall")
    for k in PNAMES:
        lo, hi = next((p[1], p[2]) for p in PARAMS if p[0] == k)
        u = to_unit(k, best["params"][k])
        print(f"  {k:12s} best {best['params'][k]:+.4g}{'  AT BOUND' if min(u, 1 - u) < 0.02 else ''}  top {ntop}: median "
              f"{sp[k]['median']:+.4g} [{sp[k]['p10']:+.4g}, {sp[k]['p90']:+.4g}]")
    pool.close()


def profile_cmd(args):
    """1-D profiles through the best vector (each parameter at the best +-10 / 25 % of its range, the others at the best; round 1's rule),
    the GN identifiability at the best (re-optimised half-widths, combinations, eigen-directions), and J along the sloppiest
    eigen-directions (+-0.25 / 0.5 in unit coordinates) as a check of the quadratic picture"""
    pool = make_pool(args.workers, ("train",))
    w0 = time.time()
    F = json.load(open(os.path.join(OUT, f"fit_{args.tag}.json")))
    best = {**STOCK, **F["best"]["params"]}
    scale = np.array(F["scale"])
    nh = nh_of(F.get("hmax", HZN[-1]))
    ref = _W["train"]["ref"]
    G = gn_hessian(pool, "train", best, ref, scale, nh)
    I = identifiability(G, best)
    print_ident(I, f"GN identifiability at the best of {args.tag} (J {G['J0']:.4f}, {100 * G['ok_frac']:.1f} % of entries used)")
    tasks, keys = [], []
    for i, (k, lo, hi, st, lg, *_r) in enumerate(PARAMS):
        if k in F["fixed"]:
            continue
        ub = to_unit(k, best[k])
        for du in (-0.25, -0.10, 0.10, 0.25):                         # the registered +-10 % / +-25 % of the range around the best
            u = min(1.0, max(0.0, ub + du))
            if abs(u - ub) > 1e-9:
                tasks.append(("train", {**best, k: from_unit(k, u)}, None, nh))
                keys.append((k, u))
    lam, V = np.linalg.eigh(np.asarray(G["H"]))
    for j in range(args.neig):
        for s in (-0.5, -0.25, 0.25, 0.5):
            u = np.clip(np.array([to_unit(k, best[k]) for k in PNAMES]) + s * V[:, j], 0.0, 1.0)   # clipped into the box
            tasks.append(("train", {k: from_unit(k, float(u[i])) for i, k in enumerate(PNAMES)}, None, nh))
            keys.append((f"eig{j}", s))
    J0 = objective(pool.apply(_eval, (("train", best, None, nh),))[0], ref, scale, nh=nh)
    out = {}
    for (k, x), (Y, *_r) in zip(keys, pool.imap(_eval, tasks)):
        out.setdefault(k, []).append((x, objective(Y, ref, scale, nh=nh)))
    rise = {}
    for k in PNAMES:
        if k not in out:
            continue
        ub = to_unit(k, best[k])
        side = {}
        for sgn in (-1, 1):
            edge = min(1.0, max(0.0, ub + sgn * 0.25))
            if abs(edge - ub) < 1e-9:
                side[sgn] = None
                continue
            jj = [j for u, j in out[k] if abs(u - edge) < 1e-6]
            side[sgn] = (jj[0] - J0) if jj else None
        rise[k] = {"minus": side[-1], "plus": side[1], "determined": all(r is None or r >= 0.01 for r in side.values())
                   and any(r is not None for r in side.values())}
    res = {"tag": args.tag, "J_best": J0, "nh": nh, "profiles": out, "rise_at_25pct": rise, "ident": I, "H": G["H"].tolist(),
           "grad": G["grad"].tolist(), "J_pm": G["J_pm"], "ok_frac": G["ok_frac"], "eig_lambda": lam.tolist(), "wall_s": time.time() - w0}
    json.dump(res, open(os.path.join(OUT, f"profile_{args.tag}.json"), "w"), indent=1)
    print(f"\n## 1-D profiles through the best ({args.tag}, J {J0:.4f}): J at the best -25 / -10 / +10 / +25 % of the range")
    for k in PNAMES:
        if k not in out:
            continue
        r = rise[k]
        f = lambda x: "bound" if x is None else f"{x:+.4f}"
        print(f"  {k:11s} " + " ".join(f"{u:.2f}:{j:.4f}" for u, j in out[k]) + f" | rise -25 % {f(r['minus'])} +25 % {f(r['plus'])} -> "
              f"{'determined (1-D)' if r['determined'] else 'FLAT'} | GN re-opt hw {I['params'][k]['hw_reopt_frac']:.3f}")
    for j in range(args.neig):
        if f"eig{j}" in out:
            print(f"  eigen-direction {j} (lambda {lam[j]:.3g}): " + " ".join(f"{s:+.2f}:{v - J0:+.4f}" for s, v in out[f'eig{j}']))
    print(f"[profile] {time.time() - w0:.0f} s wall")
    pool.close()


def polish_cmd(args):
    """Levenberg-Marquardt polish of a fit's best (added 23:45, AFTER the round-2 pre-registration, when the 35-generation self-test
    showed CMA-ES not converged in 30-D): per iteration the GN Hessian H and gradient g at the current best (unit coordinates), the
    steps u - (H + mu diag(H) + ridge)^-1 g for mu in 0.01 / 0.1 / 1 / 10, clipped into the box; the lowest-J step is taken if it
    lowers J, else stop. -> fit_<tag>P.json (same format, best = the polished vector)"""
    pool = make_pool(args.workers, ("train",))
    w0 = time.time()
    F = json.load(open(os.path.join(OUT, f"fit_{args.tag}.json")))
    p = {**STOCK, **F["best"]["params"]}
    scale = np.array(F["scale"])
    nh = nh_of(F.get("hmax", HZN[-1]))
    ref = _W[args.set]["ref"] if args.set == "train" else None
    if args.set != "train":
        raise SystemExit("polish runs on the training windows only")
    n = len(PNAMES)
    hist = []
    J = None
    for it in range(args.iters):
        G = gn_hessian(pool, "train", p, ref, scale, nh)
        J = G["J0"]
        u0 = np.array([to_unit(k, p[k]) for k in PNAMES])
        Hm, g = np.asarray(G["H"]), np.asarray(G["grad"])
        cands = []
        for mu in (0.01, 0.1, 1.0, 10.0):
            A = Hm + mu * np.diag(np.diag(Hm)) + RIDGE * np.eye(n)
            u = np.clip(u0 - np.linalg.solve(A, g), 0.0, 1.0)
            cands.append({k: from_unit(k, float(u[i])) for i, k in enumerate(PNAMES)})
        Js = [objective(r[0], ref, scale, nh=nh) for r in pool.map(_eval, [("train", c, None, nh) for c in cands])]
        k = int(np.argmin(Js))
        hist.append({"iter": it, "J_start": J, "J_steps": Js, "mu_taken": (0.01, 0.1, 1.0, 10.0)[k] if Js[k] < J else None,
                     "step_frac": float(np.abs(np.array([to_unit(q, cands[k][q]) for q in PNAMES]) - u0).max())})
        print(f"{time.strftime('%H:%M:%S')} [polish {args.tag}] iter {it}: J {J:.4f} -> steps " + " ".join(f"{x:.4f}" for x in Js)
              + f" (max step {hist[-1]['step_frac']:.3f} of range), {time.time() - w0:.0f} s", flush=True)
        if Js[k] >= J:
            break
        p, J = cands[k], Js[k]
    res = {**{k: v for k, v in F.items() if k not in ("trials", "best", "spread", "top_n", "top_J_max", "cma_sigma_frac")},
           "tag": args.tag + "P", "from": args.tag, "J_cma": F["best"]["J"], "polish": hist, "best": {"n": "polish", "J": J, "params": p},
           "wall_s_polish": time.time() - w0}
    json.dump(res, open(os.path.join(OUT, f"fit_{args.tag}P.json"), "w"), indent=1)
    print(f"## polish {args.tag}: J {F['best']['J']:.4f} (CMA best) -> {J:.4f}, {time.time() - w0:.0f} s")
    for k in PNAMES:
        u = to_unit(k, p[k])
        print(f"  {k:12s} {F['best']['params'][k]:+.4g} -> {p[k]:+.4g}{'  AT BOUND' if min(u, 1 - u) < 0.02 else ''}")
    pool.close()


ANK = {"LaP": 6, "LaR": 7, "RaP": 12, "RaR": 13}


def round1_vector(tag="robotA"):
    """round 1's fitted vector (fit_<tag>.json, 15 parameters) on round 2's parameter vector: the two L - R offsets split +-d/2 onto
    the ankle pitch / hip roll, the new knobs at stock (the 'before' of round 2)"""
    p1 = json.load(open(os.path.join(OUT, f"fit_{tag}.json")))["best"]["params"]
    p = {k: v for k, v in p1.items() if k in STOCK}
    p.update({"enc_ap_l": p1["enc_pitch_d"] / 2, "enc_ap_r": -p1["enc_pitch_d"] / 2, "enc_hr_l": p1["enc_hroll_d"] / 2, "enc_hr_r": -p1["enc_hroll_d"] / 2})
    return {**STOCK, **p}


def evaluate_cmd(args):
    """stock vs fitted on the training and the held-out windows: J overall / per stratum / run / component / horizon, normalised by the
    STOCK rms of each set; the signed ankle residual at 0.1 s per stratum; the fallen fraction per horizon"""
    pool = make_pool(args.workers)
    F = json.load(open(os.path.join(OUT, f"fit_{args.tag}.json")))
    best = {**STOCK, **F["best"]["params"]}
    nhf = nh_of(F.get("hmax", HZN[-1]))
    res = {"tag": args.tag, "params": best, "nh_fit": nhf}
    for name in ("train", "held"):
        ref = _W[name]["ref"]
        strata, runs = strata_of(name), runs_of(name)
        (Ys, Ss, _, ps, _), (Yb, Sb, _, pb, _), (Y1, S1, _, _, _) = pool.map(_eval, [(name, STOCK, None, None), (name, best, None, None),
                                                                                    (name, round1_vector(), None, None)])
        s_own = rms_scale(Ys, ref)
        r = {"n": int(len(ref))}
        with np.errstate(invalid="ignore"), __import__("warnings").catch_warnings():
            __import__("warnings").simplefilter("ignore", RuntimeWarning)
            # round 1's fitted vector on the same windows (the 'before'): J and the ankle bias at 0.1 s
            r["round1"] = {"J_all6": objective(Y1, ref, s_own), "J_le0.3": objective(Y1, ref, s_own, nh=nh_of(0.3)),
                           "J_fit_horizons": objective(Y1, ref, s_own, nh=nhf), "horizon": per_hzn(Y1, ref, s_own).tolist(),
                           "fell": [float((S1[:, i] != 0).mean()) for i in range(len(HZN))],
                           "comp": per_comp(Y1, ref, s_own).tolist(),
                           "ankle_bias_0.1_all": {a: 1e3 * float(np.nanmean((Y1 - ref)[:, 0, j])) for a, j in ANK.items()},
                           "ankle_bias_0.1": {s: {a: 1e3 * float(np.nanmean((Y1 - ref)[strata == s, 0, j])) for a, j in ANK.items()} for s in STRATA if (strata == s).any()},
                           "ankle_rms_0.1": {a: 1e3 * float(np.sqrt(np.nanmean((Y1 - ref)[:, 0, j] ** 2))) for a, j in ANK.items()}}
        for lab, nh in (("all6", None), ("fit_horizons", nhf), ("le0.3", nh_of(0.3))):
            sc = s_own
            r[lab] = {"all": [objective(Ys, ref, sc, nh=nh), objective(Yb, ref, sc, nh=nh)],
                      "strata": {s: [objective(Ys, ref, sc, strata == s, nh), objective(Yb, ref, sc, strata == s, nh), int((strata == s).sum())] for s in STRATA if (strata == s).any()},
                      "runs": {u: [objective(Ys, ref, sc, runs == u, nh), objective(Yb, ref, sc, runs == u, nh), int((runs == u).sum())] for u in sorted(set(runs))},
                      "comp": {c: [float(a), float(b)] for c, a, b in zip(COMP, per_comp(Ys, ref, sc, None, nh), per_comp(Yb, ref, sc, None, nh))}}
        r["horizon"] = {str(h): [float(a), float(b)] for h, a, b in zip(HZN, per_hzn(Ys, ref, s_own), per_hzn(Yb, ref, s_own))}
        r["horizon_strata"] = {s: {str(h): [float(a), float(b)] for h, a, b in zip(HZN, per_hzn(Ys, ref, s_own, strata == s), per_hzn(Yb, ref, s_own, strata == s))} for s in STRATA if (strata == s).any()}
        r["fell"] = {str(h): [float((Ss[:, i] != 0).mean()), float((Sb[:, i] != 0).mean())] for i, h in enumerate(HZN)}
        with np.errstate(invalid="ignore"), __import__("warnings").catch_warnings():
            __import__("warnings").simplefilter("ignore", RuntimeWarning)
            r["rms"] = {str(h): {c: [float(np.sqrt(np.nanmean((Ys - ref)[:, i, j] ** 2))), float(np.sqrt(np.nanmean((Yb - ref)[:, i, j] ** 2)))]
                                 for j, c in enumerate(COMP)} for i, h in enumerate(HZN)}
            # the ankle leftover: the mean SIGNED error (sim - robot, mrad) at 0.1 s per stratum, stock / fitted
            r["ankle_bias_0.1"] = {s: {a: [1e3 * float(np.nanmean((Ys - ref)[strata == s, 0, j])), 1e3 * float(np.nanmean((Yb - ref)[strata == s, 0, j]))]
                                       for a, j in ANK.items()} for s in STRATA if (strata == s).any()}
            r["ankle_bias_0.1_all"] = {a: [1e3 * float(np.nanmean((Ys - ref)[:, 0, j])), 1e3 * float(np.nanmean((Yb - ref)[:, 0, j]))] for a, j in ANK.items()}
            r["roll_bias"] = {str(h): {s: [float(np.nanmean((Ys - ref)[strata == s, i, 0])), float(np.nanmean((Yb - ref)[strata == s, i, 0]))]
                                       for s in STRATA if (strata == s).any()} for i, h in enumerate(HZN)}
        res[name] = r
        a = r["all6"]
        print(f"\n## {name} ({len(ref)} windows): J (all 6 horizons) stock {a['all'][0]:.4f} -> fitted {a['all'][1]:.4f}; the fit's horizons "
              f"{r['fit_horizons']['all'][0]:.4f} -> {r['fit_horizons']['all'][1]:.4f}; <= 0.3 s {r['le0.3']['all'][0]:.4f} -> {r['le0.3']['all'][1]:.4f}")
        print("per horizon: " + ", ".join(f"{h} s {v[0]:.3f}->{v[1]:.3f} (fell {100 * r['fell'][h][0]:.0f}->{100 * r['fell'][h][1]:.0f} %)" for h, v in r["horizon"].items()))
        print("| stratum | n | J stock | J fitted (all 6 horizons) | J <= 0.3 s stock / fitted |")
        print("|---|---|---|---|---|")
        for s, v in a["strata"].items():
            w = r["le0.3"]["strata"][s]
            print(f"| {s} | {v[2]} | {v[0]:.3f} | {v[1]:.3f} | {w[0]:.3f} / {w[1]:.3f} |")
        print("per run: " + ", ".join(f"{u} {v[0]:.3f}->{v[1]:.3f} (n {v[2]})" for u, v in a["runs"].items()))
        print("per component: " + ", ".join(f"{c} {v[0]:.2f}->{v[1]:.2f}" for c, v in a["comp"].items()))
        print(f"round 1's fit on these windows: J all 6 {r['round1']['J_all6']:.4f}, <= 0.3 s {r['round1']['J_le0.3']:.4f}, the fit's horizons {r['round1']['J_fit_horizons']:.4f}")
        print("ankle mean signed error at 0.1 s (mrad), stock -> round 1 -> round 2: " + ", ".join(f"{k} {v[0]:+.0f} -> {r['round1']['ankle_bias_0.1_all'][k]:+.0f} -> {v[1]:+.0f}" for k, v in r["ankle_bias_0.1_all"].items()))
        print("ankle rms at 0.1 s (mrad), stock -> round 1 -> round 2: " + ", ".join(f"{k} {1e3 * r['rms']['0.1'][k][0]:.0f} -> {r['round1']['ankle_rms_0.1'][k]:.0f} -> {1e3 * r['rms']['0.1'][k][1]:.0f}" for k in ANK))
        for s, v in r["ankle_bias_0.1"].items():
            print(f"   {s:9s} " + ", ".join(f"{k} {x[0]:+.0f}->{x[1]:+.0f}" for k, x in v.items()))
    json.dump(res, open(os.path.join(OUT, f"evaluate_{args.tag}.json"), "w"), indent=1)
    pool.close()


def stock_cmd(args):
    """the STOCK model's open-loop error growth with the horizon (the answer to 'why not bigger windows'): per set and horizon the roll /
    pitch rms (deg) over the windows whose sim has not fallen, the fallen fraction, the leg joints' rms (mrad), per stratum"""
    pool = make_pool(args.workers)
    res = {}
    for name in ("train", "held"):
        ref = _W[name]["ref"]
        strata = strata_of(name)
        Y, S, T, pen, wall = pool.apply(_eval, ((name, STOCK, None, None),))
        E = Y - ref
        r = {"n": int(len(ref)), "wall_s": wall, "horizon": {}}
        with np.errstate(invalid="ignore"), __import__("warnings").catch_warnings():
            __import__("warnings").simplefilter("ignore", RuntimeWarning)
            for i, h in enumerate(HZN):
                ok = S[:, i] == 0
                rr = {"roll_rms": float(np.sqrt(np.nanmean(E[:, i, 0] ** 2))), "pitch_rms": float(np.sqrt(np.nanmean(E[:, i, 1] ** 2))),
                      "roll_p90": float(np.nanpercentile(np.abs(E[:, i, 0]), 90)), "pitch_p90": float(np.nanpercentile(np.abs(E[:, i, 1]), 90)),
                      "legs_rms_mrad": float(1e3 * np.sqrt(np.nanmean(E[:, i, 2:14] ** 2))), "ankles_rms_mrad": float(1e3 * np.sqrt(np.nanmean(E[:, i, [6, 7, 12, 13]] ** 2))),
                      "fell": float((S[:, i] == 1).mean()), "blew_up": float((S[:, i] == 2).mean()), "tilt_median": float(np.nanmedian(T[:, i])),
                      "robot_roll_sd": float(np.std(ref[:, i, 0])), "robot_pitch_sd": float(np.std(ref[:, i, 1])),
                      "strata": {s: {"roll_rms": float(np.sqrt(np.nanmean(E[(strata == s) & ok, i, 0] ** 2))) if ((strata == s) & ok).any() else None,
                                     "pitch_rms": float(np.sqrt(np.nanmean(E[(strata == s) & ok, i, 1] ** 2))) if ((strata == s) & ok).any() else None,
                                     "fell": float((S[strata == s, i] != 0).mean())} for s in STRATA if (strata == s).any()}}
                r["horizon"][str(h)] = rr
        res[name] = r
        print(f"\n## stock, {name} ({len(ref)} windows, {wall:.1f} s per pass on one worker)")
        print("| horizon | roll rms (deg) | pitch rms | roll p90 / pitch p90 | legs rms (mrad) | ankles rms | fallen | blown up | robot roll / pitch sd across windows |")
        print("|---|---|---|---|---|---|---|---|---|")
        for h, rr in r["horizon"].items():
            print(f"| {h} s | {rr['roll_rms']:.2f} | {rr['pitch_rms']:.2f} | {rr['roll_p90']:.2f} / {rr['pitch_p90']:.2f} | {rr['legs_rms_mrad']:.0f} | "
                  f"{rr['ankles_rms_mrad']:.0f} | {100 * rr['fell']:.1f} % | {100 * rr['blew_up']:.1f} % | {rr['robot_roll_sd']:.2f} / {rr['robot_pitch_sd']:.2f} |")
        for s in STRATA:
            if (strata == s).any():
                print(f"   {s:9s} " + "  ".join(f"{h}: {r['horizon'][h]['strata'][s]['roll_rms'] or float('nan'):.2f}/{r['horizon'][h]['strata'][s]['pitch_rms'] or float('nan'):.2f} "
                                             f"f{100 * r['horizon'][h]['strata'][s]['fell']:.0f}%" for h in r["horizon"]))
    json.dump(res, open(os.path.join(OUT, f"stock_{WTAG}.json"), "w"), indent=1)
    pool.close()


# ── the closed-loop variant of a parameter vector ─────────────────────────────────────────────────────────────────────────────
def closed_loop_args(p, tag, cap):
    """the fitted vector -> tools/plant_variant.py arguments + tools/replay_run.sh arguments (delay rounded to 2 ms frames)"""
    r = math.sqrt(p["lr_ratio"])
    fric = []
    for side, f in (("left", r), ("right", 1.0 / r)):
        for j, g in (("hip_yaw", "fric_hip"), ("hip_pitch", "fric_hip"), ("hip_roll", "fric_hip"), ("knee", "fric_knee"),
                     ("ankle_pitch", "fric_ankle"), ("ankle_roll", "fric_ankle")):
            fric.append(f"{side}_{j}={p[g] * f:.4f}")
    pv = ["--fric", ",".join(fric), "--damp", f"legs={1.0 * p['damp_scale']:.4f}", "--armature-scale", f"legs={p['arm_scale']:.4f}",
          f"--torso-com={p['com_x']:.5f},{p['com_y']:.5f}", "--foot-mu", f"{p['foot_mu']:.4f}", "--contact-tc", f"{p['contact_tc']:.5f}"]
    gear = [p["loss_hip"] * r, p["loss_ka"] * r, p["loss_ka"] * r, p["loss_hip"] / r, p["loss_ka"] / r, p["loss_ka"] / r]
    off = np.zeros(27)
    off[:12] = [p[k] for k in ENC]                                     # round 2: per-joint offsets (reported = true + o)
    frames = int(math.floor(p["delay_ms"] / 2.0 + 0.5))
    rr = ["--delay", str(frames), "--cap", f"{cap:g}", "--gear", ",".join(f"{g:.4f}" for g in gear),
          "--enc", " ".join(f"{o:.5f}" for o in off)]
    return pv, rr


def closed_loop_extra(p):
    """round 2's knobs the rig tools above do not carry (mapped by the closed-loop side, not here): SIM_FLEX for the r2s sim copy
    ("motor index:rad per Nm", the same definition as the open-loop window) and the IMU site rotation (wxyz, site quat = q_x q_y)"""
    fl = ",".join(f"{i}:{p[k]:.6f}" for k, ii in FLEX_IDX.items() for i in ii if p[k] != 0.0)
    return {"SIM_FLEX": fl, "imu_site_quat_wxyz": [float(x) for x in mount_of(p)[1]], "imu_roll": p["imu_roll"], "imu_pitch": p["imu_pitch"]}


def variant_cmd(args):
    F = json.load(open(os.path.join(OUT, f"fit_{args.tag}.json")))
    p = {**STOCK, **F["best"]["params"]}
    pv, rr = closed_loop_args(p, args.vtag, args.cap)
    print(json.dumps({"plant_variant": [args.vtag] + pv, "replay_run": rr, "round2_extra": closed_loop_extra(p)}, indent=1))


# ── the closed-loop criteria (results/PLANT_FIT_2026-11-25.md), the cap10 scorer's metrics ───────────────────────────────────
STAMPS = {"1125b": "2026-11-25_105234_balance_lm7t_t58w_surg", "uni": "2026-11-24_114159_balance_lm7t_enc02_uni",
          "1125a": "2026-11-25_103646_balance_lm7t_t58w_surg"}


def stops_blocks(segs, t_end):
    import replay_align as ra
    B = ra.blocks_of(segs)
    out = []
    for i, (p, b0, b1, pk) in enumerate(B):
        if p == "stand":
            continue
        nxt = next((c[1] for c in B[i + 1:] if c[0] != "stand"), np.inf)
        t1 = min(b1 + 4.0, nxt, t_end)
        if t1 - b1 >= 2.0:
            out.append((p, b1, t1))
    return out


def steps_after(tt, z, stops):
    up = z > 0.015
    res = []
    for p, t0, t1 in stops:
        k = (tt >= t0) & (tt < t1)
        if k.sum() < 20:
            res.append(None)
            continue
        res.append(int(sum(np.sum(np.diff(up[k, f].astype(int)) == 1) for f in range(2))))
    return res


def lean_into(beh_rob, beh):
    sb = {(b["phase"], b["t0"]): b for b in beh}
    pr = [(a, sb[(a["phase"], a["t0"])]) for a in beh_rob if (a["phase"], a["t0"]) in sb]
    m = lambda side, i: np.mean([x[i]["roll"] for x in pr if x[0]["phase"] == side] or [np.nan])
    return 0.5 * (m("right", 0) - m("left", 0)), 0.5 * (m("right", 1) - m("left", 1)), pr


def turn_drift(pr, i):
    """the mean body-frame leftward drift (m/s) over the turnL / turnR blocks (i = 0 robot, 1 sim)"""
    return {d: (float(np.mean([x[i]["left"] for x in pr if x[0]["phase"] == d])) if any(x[0]["phase"] == d for x in pr) else None)
            for d in ("turnL", "turnR")}


def score_cmd(args):
    import actuator_id as ai
    import replay_align as ra
    import replay_fitted as rf
    import replay_gap as rg
    import replay_robot as rr
    kin = rr.Kin()
    LR = os.path.join(ROOT, "logs", "replay")
    res = {}
    for run in args.runs.split(","):
        st = STAMPS[run]
        R = ai.load_run("bag_" + st)
        rob = rf.robot_side(st)
        tt, z = ai.feet_heights(R)
        S = stops_blocks(R["plan"]["segments"], R["t_b"])
        rs = steps_after(tt, z, S)
        o = res[run] = {"robot": {"stops": rs, "falls": 0 if R["t_fall"] is None else 1}, "sim": {}}
        for v in args.variants.split(","):
            d = os.path.join(LR, f"pf_{run}_{v}")
            if not (os.path.exists(os.path.join(d, "rows.csv")) and os.path.exists(os.path.join(d, "record.json"))):
                print(f"[score] missing {d}")
                continue
            g = rg.load(d)
            rep, beh = rf.sim_side(d)
            ts, Q = ra.load_state(rep)[:2]
            zz = np.array([[f[0] for f in kin.feet(Q[k, 3:7], Q[k, 7:34])] for k in range(len(ts))])
            zz -= zz.min(axis=1, keepdims=True)
            ss = steps_after(ts, zz, S)
            Lr, Ls, pr = lean_into(rob["beh"], beh)
            dr, ds = turn_drift(pr, 0), turn_drift(pr, 1)
            rsv = [x for x in rs if x is not None]
            ssv = [x for x in ss if x is not None]
            mv = g["moving"]["roll"] or {}
            crit = {
                "r_moving_roll": {"robot": None, "sim": mv.get("r"), "pass": (mv.get("r") or -1) >= 0.6},
                "lean_into_step": {"robot": Lr, "sim": Ls, "pass": bool(abs(Ls - Lr) <= 0.3) if np.isfinite(Ls) and np.isfinite(Lr) else False},
                "steps_after_stop": {"robot": [float(np.median(rsv)), max(rsv)], "sim": [float(np.median(ssv)) if ssv else None, max(ssv) if ssv else None],
                                     "pass": bool(ssv and abs(np.median(ssv) - np.median(rsv)) <= 1 and max(ssv) >= 0.5 * max(rsv))},
                "turn_drift_sign": {"robot": dr, "sim": ds, "pass": all(dr[k] is not None and ds[k] is not None and np.sign(dr[k]) == np.sign(ds[k]) for k in dr)},
                "no_new_falls": {"robot": o["robot"]["falls"], "sim": g["falls"], "pass": g["falls"] <= o["robot"]["falls"]},
            }
            o["sim"][v] = {"crit": crit, "moving_roll": mv, "standing_roll": g["standing"]["roll"], "stops": ss,
                           "PASS": all(c["pass"] for c in crit.values())}
    json.dump(res, open(os.path.join(OUT, "score.json"), "w"), indent=1, default=float)
    for run, o in res.items():
        print(f"\n## {run}: robot steps after stop {o['robot']['stops']}")
        print("| variant | moving-roll r (>= 0.6) | moving-roll rmse | lean into step sim / robot (within 0.3) | steps after stop median / max, sim vs robot | turn drift L / R sim vs robot (m/s, sign) | falls | PASS |")
        print("|---|---|---|---|---|---|---|---|")
        for v, s in o["sim"].items():
            c = s["crit"]
            f = lambda x: "—" if x is None else f"{x:+.3f}"
            print(f"| {v} | {c['r_moving_roll']['sim']} {'P' if c['r_moving_roll']['pass'] else 'F'} | {s['moving_roll'].get('rmse')} | "
                  f"{c['lean_into_step']['sim']:+.2f} / {c['lean_into_step']['robot']:+.2f} {'P' if c['lean_into_step']['pass'] else 'F'} | "
                  f"{c['steps_after_stop']['sim']} vs {c['steps_after_stop']['robot']} {'P' if c['steps_after_stop']['pass'] else 'F'} | "
                  f"{f(c['turn_drift_sign']['sim']['turnL'])} / {f(c['turn_drift_sign']['sim']['turnR'])} vs {f(c['turn_drift_sign']['robot']['turnL'])} / "
                  f"{f(c['turn_drift_sign']['robot']['turnR'])} {'P' if c['turn_drift_sign']['pass'] else 'F'} | {c['no_new_falls']['sim']} "
                  f"{'P' if c['no_new_falls']['pass'] else 'F'} | {'PASS' if s['PASS'] else 'FAIL'} |")


GEOM = ("com_x", "com_y") + tuple(ENC) + ("imu_roll", "imu_pitch")   # round 2 names (round 1: com_x, com_y, enc_pitch_d, enc_hroll_d)
SLOTS = (44, 45, 46, 47)         # replay instances (40..47 are the replay range; 40..42 have stale state recorders on their DDS domains)
GAP_S = 20.0


def exam_running():
    import subprocess
    return subprocess.run(["pgrep", "-f", "[t]ools/exam[.]sh"], capture_output=True).returncode == 0


def replays_cmd(args):
    """the closed-loop replays: per run the stock plant (the r2s sim copy with zero gear loss = the exam's physics) and the fitted plant,
    through tools/replay_run.sh --record on instances 44..47, >= 20 s between launches, never while tools/exam.sh runs (it waits)"""
    import subprocess
    vs = args.variants.split(",")
    p = {**STOCK, **json.load(open(os.path.join(OUT, f"fit_{args.tag}.json")))["best"]["params"]} if any(v != "stock" for v in vs) else None
    vtag = "pf" + re.sub(r"[^A-Za-z0-9]", "", args.tag)
    jobs = []
    for run in args.runs.split(","):
        cap = cap_frac_of(RUN_BAGS[run])
        plan = os.path.join(RECS, "tabs_" + STAMPS[run], "replay_plan.json")
        for v in vs:
            tag = f"pf_{run}_{v}"
            d = os.path.join(ROOT, "logs", "replay", tag)
            if os.path.exists(os.path.join(d, "record.json")) and os.path.exists(os.path.join(d, "rows.csv")):
                print(f"[replays] skip {tag} (done)")
                continue
            if v == "stock":
                extra = ["--cap", f"{cap:g}", "--gear", "0,0,0"]
            else:
                # POST HOC split (2026-11-25 17:40, after the registered closed-loop verdict): fitmot = the fitted motor / contact part
                # with the geometry (torso CoM, encoder offsets) at stock; fitgeo = only the fitted geometry
                q = dict(p)
                if v == "fitmot":
                    q.update({k: STOCK[k] for k in GEOM})
                elif v == "fitgeo":
                    q = {**STOCK, **{k: p[k] for k in GEOM}}
                vt = vtag + {"fit": "", "fitmot": "mot", "fitgeo": "geo"}[v]
                pv, rr = closed_loop_args(q, vt, cap)
                scene = subprocess.run([sys.executable, os.path.join(HERE, "plant_variant.py"), vt] + pv, capture_output=True, text=True,
                                       check=True).stdout.split()[0]
                extra = ["--scene", scene] + rr
            jobs.append((tag, ["bash", os.path.join(HERE, "replay_run.sh"), plan] + extra + ["--tag", tag, "--record"]))
    running, last = {}, 0.0
    os.makedirs(OUT, exist_ok=True)
    for tag, cmd in jobs:
        while True:
            for k, (t_, pr) in list(running.items()):
                if pr.poll() is not None:
                    print(f"{time.strftime('%H:%M:%S')} [replays] {t_} on {k} finished (rc {pr.returncode})", flush=True)
                    del running[k]
            free = [k for k in SLOTS if k not in running]
            if exam_running():
                print(f"{time.strftime('%H:%M:%S')} [replays] an exam is running: waiting", flush=True)
                time.sleep(30)
                continue
            if free and time.time() - last >= GAP_S:
                break
            time.sleep(2)
        k = free[0]
        c = cmd + ["--instance", str(k)]
        log = open(os.path.join(OUT, f"launch_{tag}.log"), "w")
        running[k] = (tag, subprocess.Popen(c, stdout=log, stderr=subprocess.STDOUT, cwd=ROOT))
        last = time.time()
        print(f"{time.strftime('%H:%M:%S')} [replays] launch {tag} on instance {k}: {' '.join(c[3:])}", flush=True)
    for k, (t_, pr) in running.items():
        pr.wait()
        print(f"{time.strftime('%H:%M:%S')} [replays] {t_} on {k} finished (rc {pr.returncode})", flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sp = ap.add_subparsers(dest="cmd", required=True)
    sp.add_parser("windows")
    a = sp.add_parser("selftest")
    a.add_argument("--gens", type=int, default=80); a.add_argument("--pop", type=int, default=28); a.add_argument("--workers", type=int, default=14)
    a.add_argument("--modes", default="clean,noise"); a.add_argument("--hmax", type=float, default=HZN[-1]); a.add_argument("--no-gn", action="store_true")
    a = sp.add_parser("fit")
    a.add_argument("--gens", type=int, default=100); a.add_argument("--pop", type=int, default=28); a.add_argument("--workers", type=int, default=14)
    a.add_argument("--tag", default="v2A"); a.add_argument("--fixed", default=""); a.add_argument("--hmax", type=float, default=HZN[-1])
    a.add_argument("--seed", type=int, default=SEED); a.add_argument("--x0", default="centre", choices=("centre", "stock"))
    a = sp.add_parser("profile")
    a.add_argument("--tag", default="v2A"); a.add_argument("--neig", type=int, default=4); a.add_argument("--workers", type=int, default=14)
    a = sp.add_parser("evaluate")
    a.add_argument("--tag", default="v2A"); a.add_argument("--workers", type=int, default=14)
    a = sp.add_parser("polish")
    a.add_argument("--tag", default="v2A"); a.add_argument("--iters", type=int, default=3); a.add_argument("--workers", type=int, default=14)
    a.add_argument("--set", default="train")
    a = sp.add_parser("stock")
    a.add_argument("--workers", type=int, default=2)
    a = sp.add_parser("variant")
    a.add_argument("--tag", default="robot"); a.add_argument("--vtag", required=True); a.add_argument("--cap", type=float, required=True)
    a = sp.add_parser("score")
    a.add_argument("--runs", default="1125b,uni"); a.add_argument("--variants", default="stock,fit")
    a = sp.add_parser("replays")
    a.add_argument("--tag", default="robot"); a.add_argument("--runs", default="1125b,uni,1125a"); a.add_argument("--variants", default="stock,fit")
    args = ap.parse_args()
    {"replays": replays_cmd, "windows": windows_cmd, "selftest": selftest_cmd, "fit": fit_cmd, "profile": profile_cmd, "evaluate": evaluate_cmd,
     "variant": variant_cmd, "score": score_cmd, "stock": stock_cmd, "polish": polish_cmd}[args.cmd](args)


if __name__ == "__main__":
    main()
