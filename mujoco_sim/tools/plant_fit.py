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
H = 0.3                          # window horizon (s)
HZN = (0.1, 0.2, 0.3)            # scoring horizons (s)
NSTEP = int(round(H / DT))
HIDX = [int(round(h / DT)) for h in HZN]
ANCHOR_XY = (-8.0, 0.0)
NPRE = 9                         # wire history frames before t0 (delay up to 8 frames + 1 for the interpolation)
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
    ("enc_pitch_d", -0.10, 0.10, 0.0,   False, "rad",  "ankle-pitch encoder offset L - R: o_L = +d/2, o_R = -d/2 (reported = true + o)"),
    ("enc_hroll_d", -0.04, 0.04, 0.0,   False, "rad",  "hip-roll encoder offset L - R: o_L = +d/2, o_R = -d/2"),
]
PNAMES = [p[0] for p in PARAMS]
STOCK = {p[0]: p[3] for p in PARAMS}
# the self-test's planted values (chosen before any fit: robot-like guesses, away from stock and from the bounds)
PLANTED = {"fric_hip": 5.0, "fric_knee": 3.0, "fric_ankle": 1.5, "loss_hip": 0.20, "loss_ka": 0.10, "damp_scale": 1.8, "arm_scale": 1.3,
           "lr_ratio": 0.85, "delay_ms": 9.0, "com_y": 0.010, "com_x": -0.015, "foot_mu": 0.7, "contact_tc": 0.012,
           "enc_pitch_d": -0.08, "enc_hroll_d": 0.02}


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
    p0, pm, p1 = ai.phase_at(R, np.array([t0 + 1e-4, t0 + H / 2, t0 + H]))
    if not (p0 == pm == p1):
        return None                                                   # a command change inside the window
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
    quat /= np.linalg.norm(quat)
    pel = rr.qmul(quat[None], rr.qz(np.array([q0[12]]) * -1.0))[0]       # torso IMU -> pelvis
    g = ip(R["gyro"], np.array([t0]))[0]
    c, s = math.cos(q0[12]), math.sin(q0[12])
    w0 = np.array([c * g[0] - s * g[1], s * g[0] + c * g[1], g[2] - dq0[12]])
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
    tf = t0 - DT * np.arange(NPRE, 0, -1)
    i = np.clip(np.searchsorted(tg, tf + 1e-9, side="right") - 1, 0, len(tg) - 1)
    hist = CUR[i].copy()
    qf = ip(R["q"], tf)
    hist[:, :13] = np.clip(hist[:, :13], qf[:, :13] - A["capw"], qf[:, :13] + A["capw"])
    tw = t0 + DT * np.arange(NSTEP + 1)
    Cq = rol.hold(R["tu"], R["U"], tw)
    FF = rol.hold(A["ff_t"], A["ff_v"], tw).copy()
    age = tw - A["ff_t"][np.clip(np.searchsorted(A["ff_t"], tw, side="right") - 1, 0, len(A["ff_t"]) - 1)]
    FF[age > rol.TAU_FF_LAPSE] = 0.0
    th = t0 + np.array(HZN)
    ref = np.zeros((len(HZN), 15))
    ref[:, 0] = np.interp(th, t, A["roll"])
    ref[:, 1] = np.interp(th, t, A["pitch"])
    ref[:, 2:] = ip(R["q"][:, :13], th)
    return {"q0": q0, "dq0": dq0, "quat0": pel, "w0": w0, "v0": v0, "cur0": CUR[-1].copy(), "hist": hist, "Cq": Cq, "FF": FF,
            "ref": ref, "kp": A["kp"], "kd": A["kd"], "capw": A["capw"], "cap": A["cap"]}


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
        data = {k: [] for k in ("q0", "dq0", "quat0", "w0", "v0", "cur0", "hist", "Cq", "FF", "ref", "kp", "kd", "capw", "cap")}
        for tag, t0, s in W:
            P = prep_window(aux[tag], t0)
            for k in data:
                data[k].append(P[k])
        np.savez_compressed(os.path.join(OUT, f"windows_{name}.npz"), **{k: np.array(v) for k, v in data.items()})
        meta = {"set": name, "runs": runs, "bags": {r: RUN_BAGS[r] for r in runs}, "cap": {r: aux[r]["cap"] for r in runs},
                "seed": SEED, "H": H, "horizons": HZN, "grid_s": GRID, "min_gap_s": MIN_GAP, "stop_s": STOP_S, "target": TARGET,
                "candidates": {s: len(cands[s]) for s in STRATA},
                "windows": [{"run": tag, "t0": t0, "stratum": s} for tag, t0, s in W]}
        json.dump(meta, open(os.path.join(OUT, f"windows_{name}.json"), "w"), indent=0)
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
        self.off = np.zeros(27)
        self.off[4], self.off[10] = p["enc_pitch_d"] / 2.0, -p["enc_pitch_d"] / 2.0
        self.off[2], self.off[8] = p["enc_hroll_d"] / 2.0, -p["enc_hroll_d"] / 2.0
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

    def run(self, W, idx):
        """the windows idx of the window set W -> Y[len(idx), 3, 15]: the sim's IMU-equivalent roll / pitch (deg) and reported q[:13]
        at the horizons; NaN rows where the sim blew up"""
        mj, m, d = self.mj, self.m, self.d
        import replay_openloop as rol
        sl = rol.SLEW * DT
        off, eff, cr = self.off, self.eff, self.cr
        lo, a = self.dlo, self.da
        Y = np.full((len(idx), len(HZN), 15), np.nan)
        hist = np.empty((NPRE + NSTEP + 1, 27))
        tx = self.torso
        for k, w in enumerate(idx):
            mj.mj_resetData(m, d)
            d.qpos[0:3] = (ANCHOR_XY[0], ANCHOR_XY[1], 1.0)                # far from the scene's desk (replay_openloop's anchor)
            d.qpos[3:7] = W["quat0"][w]
            d.qpos[7:34] = W["q0"][w] - off
            mj.mj_kinematics(m, d)
            d.qpos[2] = 1.0 - self.zlow() - self.pen
            d.qvel[0:3] = W["v0"][w]
            d.qvel[3:6] = W["w0"][w]
            d.qvel[6:33] = W["dq0"][w]
            mj.mj_forward(m, d)
            hist[:NPRE] = W["hist"][w]
            cur = W["cur0"][w].copy()
            Cq, FF, kp, kd, cw = W["Cq"][w], W["FF"][w], W["kp"][w], W["kd"][w], W["capw"][w]
            kh = 0
            ok = True
            for n in range(NSTEP + 1):
                qr = d.qpos[7:34] + off
                dq = d.qvel[6:33]
                cur += np.clip(Cq[n] - cur, -sl, sl)
                wire = hist[NPRE + n]
                wire[:] = cur
                wire[:13] = np.clip(cur[:13], qr[:13] - cw, qr[:13] + cw)
                i = NPRE + n - lo
                wq = (1.0 - a) * hist[i] + a * hist[i - 1]
                tau = kp * (wq - qr) - kd * dq
                tau[13:] += FF[n]
                tau[:12] -= eff * np.abs(tau[:12]) * np.tanh(dq[:12] / 0.05)
                d.ctrl[:] = np.clip(tau, -cr, cr)
                if n == HIDX[kh]:
                    xm = d.xmat[tx]
                    Y[k, kh, 0] = math.degrees(math.asin(max(-1.0, min(1.0, xm[7]))))      # roll = asin(-g_b,y), g_b = -R[2, :]
                    Y[k, kh, 1] = math.degrees(math.asin(max(-1.0, min(1.0, -xm[6]))))     # pitch = asin(g_b,x)
                    Y[k, kh, 2:] = qr[:13]
                    kh += 1
                    if kh == len(HIDX):
                        break
                mj.mj_step(m, d)
                if not np.isfinite(d.qacc[0]):
                    ok = False
                    break
            if not ok or not np.all(np.isfinite(Y[k])):
                Y[k] = np.nan
        return Y


# ── the worker pool ───────────────────────────────────────────────────────────────────────────────────────────────────────────
_G = {}


def _init(sets, q_stand, nice):
    try:
        os.nice(nice)
    except OSError:
        pass
    _G["W"] = {s: dict(np.load(os.path.join(OUT, f"windows_{s}.npz"))) for s in sets}
    _G["plant"] = Plant()
    _G["q_stand"] = q_stand
    _G["pen"] = _G["plant"].settle_pen(q_stand)


def _eval(task):
    """(set, params, idx or None) -> (Y, pen, wall s)"""
    s, p, idx = task
    w0 = time.time()
    P = _G["plant"]
    P.apply(p)
    P.pen = _G["pen"]                 # the STOCK plant's static penetration for every trial (a per-trial settle is noisy at +-0.5 mm)
    W = _G["W"][s]
    idx = np.arange(len(W["q0"])) if idx is None else np.asarray(idx)
    Y = P.run(W, idx)
    return Y.astype(np.float32), P.pen, time.time() - w0


def make_pool(n, sets=("train", "held")):
    import multiprocessing as mp
    Wt = np.load(os.path.join(OUT, "windows_train.npz"))
    meta = json.load(open(os.path.join(OUT, "windows_train.json")))
    st = np.array([w["stratum"] == "stand" for w in meta["windows"]])
    q_stand = np.median(Wt["q0"][st], axis=0)                          # the stand pose of the penetration settle
    return mp.get_context("fork").Pool(n, initializer=_init, initargs=(sets, q_stand, 10))


def strata_of(name):
    return np.array([w["stratum"] for w in json.load(open(os.path.join(OUT, f"windows_{name}.json")))["windows"]])


def runs_of(name):
    return np.array([w["run"] for w in json.load(open(os.path.join(OUT, f"windows_{name}.json")))["windows"]])


NAN_PEN = 25.0                   # a window whose sim blew up costs (5 stock rms)^2 per entry


def objective(Y, ref, scale, sel=None):
    """J = mean over windows / horizons / components of ((sim - robot) / s)^2"""
    E = (Y - ref) / scale[None]
    if sel is not None:
        E = E[sel]
    Q = np.where(np.isfinite(E), E * E, NAN_PEN)
    return float(Q.mean())


def per_comp(Y, ref, scale, sel=None):
    E = (Y - ref) / scale[None]
    if sel is not None:
        E = E[sel]
    Q = np.where(np.isfinite(E), E * E, NAN_PEN)
    return Q.mean(axis=(0, 1))


def rms_scale(Y, ref):
    """the stock model's rms error per horizon and component (the objective's normaliser)"""
    E = Y - ref
    return np.sqrt(np.nanmean(E * E, axis=0))


# ── the optimiser ─────────────────────────────────────────────────────────────────────────────────────────────────────────────
def distributions():
    import optuna
    return {n: optuna.distributions.FloatDistribution(lo, hi, log=lg) for n, lo, hi, st, lg, *_ in PARAMS}


def run_cma(pool, name, ref, scale, gens, pop, tag, fixed=None, x0=None, seed=SEED):
    """CMA-ES (Optuna CmaEsSampler, search space normalised to [0, 1], sigma0 1/6, popsize pop) on the window set `name` against
    `ref`; trial 0 = the stock vector (enqueued). fixed = params held at a value (not searched). -> study, records"""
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
        tasks = [(name, {**t.params, **fixed}, None) for t in trials]
        for t, (Y, pen, wall) in zip(trials, pool.imap(_eval, tasks)):
            J = objective(Y, ref, scale)
            bad = int(np.isnan(Y[:, 0, 0]).sum())
            t.set_user_attr("pen_mm", pen * 1e3)
            t.set_user_attr("nan_windows", bad)
            t.set_user_attr("J_strata", {s: objective(Y, ref, scale, strata == s) for s in STRATA})
            study.tell(t, J)
            rec.append({"n": t.number, "J": J, "params": {**t.params, **fixed}, "pen_mm": pen * 1e3, "nan": bad, "wall": wall})
    study.enqueue_trial({k: STOCK[k] for k in dists})
    tell([study.ask(dists)])
    print(f"[{tag}] trial 0 (stock) J {rec[0]['J']:.4f}, {rec[0]['wall']:.1f} s per trial", flush=True)
    for g in range(gens):
        tell([study.ask(dists) for _ in range(pop)])
        best = min(rec, key=lambda r: r["J"])
        if g % 5 == 4 or g == gens - 1:
            print(f"[{tag}] gen {g + 1}/{gens}: {len(rec)} trials, best J {best['J']:.4f} (trial {best['n']}), this gen median "
                  f"{np.median([r['J'] for r in rec[-pop:]]):.4f}, {time.time() - w_all:.0f} s", flush=True)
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


def selftest_cmd(args):
    """planted parameters -> a synthetic 'robot' (the open-loop sim itself, same windows, same commands) -> the same fit"""
    pool = make_pool(args.workers)
    w0 = time.time()
    Wt = dict(np.load(os.path.join(OUT, "windows_train.npz")))
    Ysyn, pen_syn, _ = _eval_local(pool, "train", PLANTED)
    Ystock, _, _ = _eval_local(pool, "train", STOCK)
    out = {"planted": PLANTED, "pen_planted_mm": pen_syn * 1e3}
    for mode in args.modes.split(","):
        ref = Ysyn.astype(np.float64).copy()
        if mode == "noise":
            # model error stand-in: iid Gaussian noise at 50 % of the stock-vs-ROBOT rms error per horizon / component
            s_rob = rms_scale(Ystock, Wt["ref"])
            ref = ref + np.random.default_rng(SEED + 1).normal(0.0, 0.5, ref.shape) * s_rob[None]
        scale = rms_scale(Ystock, ref)
        study, rec = run_cma(pool, "train", ref, scale, args.gens, args.pop, f"selftest_{mode}")
        best = min(rec, key=lambda r: r["J"])
        sp, ntop, jtop = spread(rec)
        sig = cma_sigma(study, PNAMES)
        J_planted = objective(Ysyn, ref, scale)
        tab = {}
        for i, k in enumerate(PNAMES):
            lo, hi = PARAMS[i][1], PARAMS[i][2]
            err_u = abs(to_unit(k, best["params"][k]) - to_unit(k, PLANTED[k]))
            spr_u = abs(to_unit(k, sp[k]["p90"]) - to_unit(k, sp[k]["p10"]))
            tab[k] = {"planted": PLANTED[k], "best": best["params"][k], "top_median": sp[k]["median"], "top_p10": sp[k]["p10"],
                      "top_p90": sp[k]["p90"], "err_frac_range": err_u, "spread_frac_range": spr_u,
                      "cma_sigma_frac": (sig or {}).get(k),
                      "recovered": bool(err_u <= 0.10 and spr_u <= 0.20)}
        out[mode] = {"best_J": best["J"], "J_planted": J_planted, "n_trials": len(rec), "top_n": ntop, "top_J_max": jtop, "table": tab,
                     "wall_s": time.time() - w0}
        json.dump(out, open(os.path.join(OUT, "selftest.json"), "w"), indent=1)
        print(f"\n## self-test ({mode}): best J {best['J']:.4f} (planted vector {J_planted:.4f}), {len(rec)} trials, top {ntop}")
        print("| parameter | planted | best | top median [p10, p90] | error / range | spread / range | recovered |")
        print("|---|---|---|---|---|---|---|")
        for k, r in tab.items():
            print(f"| {k} | {r['planted']:.4g} | {r['best']:.4g} | {r['top_median']:.4g} [{r['top_p10']:.4g}, {r['top_p90']:.4g}] | "
                  f"{r['err_frac_range']:.3f} | {r['spread_frac_range']:.3f} | {'yes' if r['recovered'] else 'NO'} |", flush=True)
    pool.close()
    print(f"[selftest] {time.time() - w0:.0f} s wall")


def _eval_local(pool, name, p):
    return pool.apply(_eval, ((name, p, None),))


def fit_cmd(args):
    pool = make_pool(args.workers)
    w0 = time.time()
    Wt = dict(np.load(os.path.join(OUT, "windows_train.npz")))
    ref = Wt["ref"]
    Ystock, pen, _ = _eval_local(pool, "train", STOCK)
    scale = rms_scale(Ystock, ref)
    fixed = json.loads(args.fixed) if args.fixed else {}
    x0 = {k: STOCK[k] for k in PNAMES if k not in fixed} if args.x0 == "stock" else None    # None = the centre of the box
    study, rec = run_cma(pool, "train", ref, scale, args.gens, args.pop, args.tag, fixed=fixed, x0=x0, seed=args.seed)
    best = min(rec, key=lambda r: r["J"])
    sp, ntop, jtop = spread(rec)
    sig = cma_sigma(study, [k for k in PNAMES if k not in fixed])
    res = {"tag": args.tag, "fixed": fixed, "seed": args.seed, "x0": args.x0, "scale": scale.tolist(), "stock_pen_mm": pen * 1e3, "n_trials": len(rec), "best": best,
           "top_n": ntop, "top_J_max": jtop, "spread": sp, "cma_sigma_frac": sig, "wall_s": time.time() - w0,
           "trials": [{"n": r["n"], "J": r["J"], "params": r["params"]} for r in rec]}
    json.dump(res, open(os.path.join(OUT, f"fit_{args.tag}.json"), "w"), indent=1)
    print(f"\n## fit {args.tag}: best J {best['J']:.4f} (trial {best['n']}) of {len(rec)} trials, {time.time() - w0:.0f} s wall")
    for k in PNAMES:
        print(f"  {k:12s} best {best['params'][k]:+.4g}  top {ntop}: median {sp[k]['median']:+.4g} [{sp[k]['p10']:+.4g}, {sp[k]['p90']:+.4g}]")
    pool.close()


def profile_cmd(args):
    """1-D profiles through the best vector: each parameter on npts points over its range, the others at the best"""
    pool = make_pool(args.workers)
    F = json.load(open(os.path.join(OUT, f"fit_{args.tag}.json")))
    best = F["best"]["params"]
    scale = np.array(F["scale"])
    ref = dict(np.load(os.path.join(OUT, "windows_train.npz")))["ref"]
    tasks, keys = [], []
    for i, (k, lo, hi, st, lg, *_r) in enumerate(PARAMS):
        if k in F["fixed"]:
            continue
        xs = list(np.geomspace(lo, hi, args.npts) if lg else np.linspace(lo, hi, args.npts))
        ub = to_unit(k, best[k])
        for du in (-0.25, -0.10, 0.10, 0.25):                         # the registered +-10 % / +-25 % of the range around the best
            xs.append(from_unit(k, min(1.0, max(0.0, ub + du))))
        for x in sorted(set(float(v) for v in xs)):
            tasks.append(("train", {**best, k: float(x)}, None))
            keys.append((k, float(x)))
    out = {}
    for (k, x), (Y, pen, _) in zip(keys, pool.imap(_eval, tasks)):
        out.setdefault(k, []).append((x, objective(Y, ref, scale)))
    J0 = F["best"]["J"]
    rise = {}
    for k, v in out.items():
        ub = to_unit(k, best[k])
        side = {}
        for sgn in (-1, 1):
            edge = min(1.0, max(0.0, ub + sgn * 0.25))
            if abs(edge - ub) < 1e-9:
                side[sgn] = None                                       # at the bound on this side
                continue
            jj = [j for x, j in v if abs(to_unit(k, x) - edge) < 1e-6]
            side[sgn] = (jj[0] - J0) if jj else None
        rise[k] = {"minus": side[-1], "plus": side[1], "determined": all(r is None or r >= 0.01 for r in side.values())
                   and any(r is not None for r in side.values())}
    res = {"tag": args.tag, "J_best": J0, "profiles": out, "rise_at_25pct": rise}
    json.dump(res, open(os.path.join(OUT, f"profile_{args.tag}.json"), "w"), indent=1)
    print(f"## 1-D profiles through the best ({args.tag}, J {J0:.4f}): J over each parameter's range (+ the best +-10 / 25 % of range)")
    for k, v in out.items():
        r = rise[k]
        print(f"  {k:12s} " + " ".join(f"{x:+.3g}:{j:.4f}" for x, j in v) + f" | rise at -25 % {r['minus']} +25 % {r['plus']} -> "
              f"{'determined' if r['determined'] else 'FLAT'}")
    pool.close()


def evaluate_cmd(args):
    """stock vs fitted on the training and the held-out windows, per stratum and per run, normalised by the STOCK rms of each set"""
    pool = make_pool(args.workers)
    F = json.load(open(os.path.join(OUT, f"fit_{args.tag}.json")))
    best = F["best"]["params"]
    res = {"tag": args.tag, "params": best}
    for name in ("train", "held"):
        W = dict(np.load(os.path.join(OUT, f"windows_{name}.npz")))
        ref = W["ref"]
        strata, runs = strata_of(name), runs_of(name)
        (Ys, ps, _), (Yb, pb, _) = pool.map(_eval, [(name, STOCK, None), (name, best, None)])
        s_own = rms_scale(Ys, ref)
        s_tr = np.array(F["scale"])
        r = {"n": int(len(ref)), "pen_mm": [ps * 1e3, pb * 1e3]}
        for lab, sc in (("own", s_own), ("train_scale", s_tr)):
            r[lab] = {"all": [objective(Ys, ref, sc), objective(Yb, ref, sc)],
                      "strata": {s: [objective(Ys, ref, sc, strata == s), objective(Yb, ref, sc, strata == s), int((strata == s).sum())] for s in STRATA if (strata == s).any()},
                      "runs": {u: [objective(Ys, ref, sc, runs == u), objective(Yb, ref, sc, runs == u), int((runs == u).sum())] for u in sorted(set(runs))},
                      "comp": {c: [float(a), float(b)] for c, a, b in zip(COMP, per_comp(Ys, ref, sc), per_comp(Yb, ref, sc))},
                      "horizon": {str(h): [float(np.mean(np.where(np.isfinite((Ys - ref) / sc), ((Ys - ref) / sc) ** 2, NAN_PEN)[:, i])),
                                           float(np.mean(np.where(np.isfinite((Yb - ref) / sc), ((Yb - ref) / sc) ** 2, NAN_PEN)[:, i]))] for i, h in enumerate(HZN)}}
        # signed: the mean roll error at 0.3 s per stratum (deg), stock vs fitted (does the fit remove a bias?)
        r["roll_bias_0.3"] = {s: [float(np.nanmean((Ys - ref)[strata == s, 2, 0])), float(np.nanmean((Yb - ref)[strata == s, 2, 0]))] for s in STRATA if (strata == s).any()}
        r["rms_0.3_deg_rad"] = {c: [float(np.sqrt(np.nanmean((Ys - ref)[:, 2, i] ** 2))), float(np.sqrt(np.nanmean((Yb - ref)[:, 2, i] ** 2)))] for i, c in enumerate(COMP)}
        res[name] = r
        print(f"\n## {name} ({len(ref)} windows): J stock {r['own']['all'][0]:.4f} -> fitted {r['own']['all'][1]:.4f} (own-stock scale); "
              f"on the training scale {r['train_scale']['all'][0]:.4f} -> {r['train_scale']['all'][1]:.4f}")
        print("| stratum | n | J stock | J fitted | roll bias at 0.3 s stock / fitted (deg) |")
        print("|---|---|---|---|---|")
        for s, v in r["own"]["strata"].items():
            b = r["roll_bias_0.3"][s]
            print(f"| {s} | {v[2]} | {v[0]:.3f} | {v[1]:.3f} | {b[0]:+.2f} / {b[1]:+.2f} |")
        print("per run: " + ", ".join(f"{u} {v[0]:.3f}->{v[1]:.3f} (n {v[2]})" for u, v in r["own"]["runs"].items()))
        print("per component: " + ", ".join(f"{c} {v[0]:.2f}->{v[1]:.2f}" for c, v in r["own"]["comp"].items()))
    json.dump(res, open(os.path.join(OUT, f"evaluate_{args.tag}.json"), "w"), indent=1)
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
    off[4], off[10] = p["enc_pitch_d"] / 2.0, -p["enc_pitch_d"] / 2.0
    off[2], off[8] = p["enc_hroll_d"] / 2.0, -p["enc_hroll_d"] / 2.0
    frames = int(math.floor(p["delay_ms"] / 2.0 + 0.5))
    rr = ["--delay", str(frames), "--cap", f"{cap:g}", "--gear", ",".join(f"{g:.4f}" for g in gear),
          "--enc", " ".join(f"{o:.5f}" for o in off)]
    return pv, rr


def variant_cmd(args):
    F = json.load(open(os.path.join(OUT, f"fit_{args.tag}.json")))
    p = {**STOCK, **F["best"]["params"]}
    pv, rr = closed_loop_args(p, args.vtag, args.cap)
    print(json.dumps({"plant_variant": [args.vtag] + pv, "replay_run": rr}, indent=1))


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


GEOM = ("com_x", "com_y", "enc_pitch_d", "enc_hroll_d")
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
    a.add_argument("--gens", type=int, default=80); a.add_argument("--pop", type=int, default=20); a.add_argument("--workers", type=int, default=20)
    a.add_argument("--modes", default="clean,noise")
    a = sp.add_parser("fit")
    a.add_argument("--gens", type=int, default=100); a.add_argument("--pop", type=int, default=20); a.add_argument("--workers", type=int, default=20)
    a.add_argument("--tag", default="robot"); a.add_argument("--fixed", default="")
    a.add_argument("--seed", type=int, default=SEED); a.add_argument("--x0", default="centre", choices=("centre", "stock"))
    a = sp.add_parser("profile")
    a.add_argument("--tag", default="robot"); a.add_argument("--npts", type=int, default=9); a.add_argument("--workers", type=int, default=20)
    a = sp.add_parser("evaluate")
    a.add_argument("--tag", default="robot"); a.add_argument("--workers", type=int, default=20)
    a = sp.add_parser("variant")
    a.add_argument("--tag", default="robot"); a.add_argument("--vtag", required=True); a.add_argument("--cap", type=float, required=True)
    a = sp.add_parser("score")
    a.add_argument("--runs", default="1125b,uni"); a.add_argument("--variants", default="stock,fit")
    a = sp.add_parser("replays")
    a.add_argument("--tag", default="robot"); a.add_argument("--runs", default="1125b,uni,1125a"); a.add_argument("--variants", default="stock,fit")
    args = ap.parse_args()
    {"replays": replays_cmd, "windows": windows_cmd, "selftest": selftest_cmd, "fit": fit_cmd, "profile": profile_cmd, "evaluate": evaluate_cmd,
     "variant": variant_cmd, "score": score_cmd}[args.cmd](args)


if __name__ == "__main__":
    main()
