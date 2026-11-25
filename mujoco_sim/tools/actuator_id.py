#!/usr/bin/env python3
"""actuator_id.py robot|demand|openloop|report -- per-joint ACTUATOR identification of the H1-2 legs from the robot's rosbags, robot vs
the MuJoCo rig, lateral (roll) joints first (real2sim, 2026-11-24). Analysis only: reads bags, tab logs and finished replay dirs;
never starts a rig and never writes outside logs/replay/actuator_id/.

What the robot records (bag_read.py) and what it lets us identify
  /BridgeModule/joints_imu_b  q, dq, tau_est of the 27 motors + the torso IMU, stamped by the Bridge getter (ji_ts = CLOCK_MONOTONIC
                              ms mod 100 s on pc4; the bag's own time is the recorder's receive time, 0..3 ms later and jittery)
  /BridgeModule/joint_set_body  MovementModule's 27 targets (SDK order, encoder-corrected rad) + its publish stamp (the SAME
                              monotonic clock, col 27) + the obs age (col 28)
  The Bridge setter (BridgeModule/main/setter/joint_set.py) turns a held target into the wire command every tick (1 kHz on the
  robot, BRIDGE_TICK_HZ default; one tick per 2 ms frame on a lock-step rig):
      cur   <- cur + clip(target - cur, +-rate dt)            rate = 4 x [23 23 23 14 9 9] rad/s (legs), 92 torso
      wire   = clip(cur, q - w, q + w)                         w = 0.6 tau_lim / kp: hips / knees / ankle roll 0.6 rad, ankle pitch 0.9
  and the motor applies tau = kp (wire - q) - kd dq. This tool rebuilds the wire command at 1 kHz from the bag (validated against the
  Bridge's own 1 Hz "TAU CAP binding" tick counts) and fits, per joint, with a pure delay L scanned on a 0.5 ms grid:
      tau_est(t) = kp_eff (wire(t - L) - q(t)) - kd_eff dq(t) + F sign(dq(t)) + c
  tau_est is the motor's CURRENT-based torque estimate (no torque sensor in the H1-2 joints): it shows the electromagnetic torque the
  driver produced -- the PD law, its delay and its saturation -- but NOT gearbox friction, which acts after it. Friction and the
  joint's actual motion are identified separately by the open-loop step (openloop): the rig's MJCF driven with the robot's own wire
  commands from the robot's own state, and the robot's measured q as the reference.

Subcommands
  robot      per bag: the PD-law fit per leg joint, the cap-binding share (1 kHz ticks of walking time, the Bridge's log count as the
             check), stance / swing split, left vs right -> logs/replay/actuator_id/robot_<tag>.json
  demand     per bag: the walk policy's actions per command phase -- the robot's logged actions, and the SAME reconstruction on both
             sides (state at the policy frames -> obs with finite-difference gyro / joint velocity, recursive last action -> ONNX)
             applied to the robot's bag and to the closed-loop sim replay's state.bin; needs onnxruntime (the isaacsim env)
             -> logs/replay/actuator_id/demand_<tag>.json
  openloop   per bag: short open-loop windows (the rig's MJCF, MuJoCo python, the robot's state + the robot's targets through the
             Bridge's slew / cap, the rig's 2-frame wire delay) -> the sim's joint response vs the robot's measured one, and a scan of
             the sim actuator parameters (extra delay, frictionloss, damping) -> logs/replay/actuator_id/openloop_<tag>.json
  report     figures + the summary table from the JSONs (logs/replay/actuator_id/*.png, summary.json)

  ~/miniconda3/envs/tv/bin/python tools/actuator_id.py robot
  ~/miniconda3/envs/isaacsim/bin/python tools/actuator_id.py demand
"""
import argparse
import json
import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import bag_read as br  # noqa: E402

ROOT = os.path.abspath(os.path.join(HERE, ".."))
OUT = os.path.join(ROOT, "logs", "replay", "actuator_id")
BAGS = os.path.expanduser("~/robot_bags")
REPLAY = os.path.join(ROOT, "logs", "replay")
POLICY_DIR = os.path.expanduser("~/Projects/robot_projects/repos/Aspired_Robot_Project/MovementModule/policy")

# tag -> (bag, closed-loop sim replay with the zero-offset rig (its rig.log has the sim Bridge's TAU CAP lines),
#         a closed-loop replay of the same run with state.bin (the sim's 27 joints + base at 50 Hz) or None)
RUNS = {
    "uni":   ("bag_2026-11-24_114159_balance_lm7t_enc02_uni", "fit_1124_uni_zero", "vid_lm7t_enc02_uni_zero"),
    "cover": ("bag_2026-11-24_160401_balance_lm7t_enc02_cover", "fit_1124_cover_zero", "fit_1124_cover_zero"),
    "surg1": ("bag_2026-11-24_161335_balance_lm7t_t58w_surg", "fit_1124_surg1_zero", None),
    "surg2": ("bag_2026-11-24_161813_balance_lm7t_t58w_surg", "fit_1124_surg2_zero", None),
    "enc02": ("bag_2026-11-23_091854_balance_lm7s_enc02", "fit_1123_enc02_zero", "vid_lm7s_enc02_zero"),
    "t58":   ("bag_2026-11-23_092509_balance_s5_t58", "fit_1123_t58_zero", None),
    "t94":   ("bag_2026-11-23_105404_balance_s5_t94", "fit_1123_t94_zero", None),
    "t28w":  ("bag_2026-11-20_165257_balance_lm7r_encup_t28w", "fit_1120_t28w_zero", "vid_lm7r_encup_t28w_zero"),
}

NAMES = ["L hip yaw", "L hip pitch", "L hip roll", "L knee", "L ankle pitch", "L ankle roll",
         "R hip yaw", "R hip pitch", "R hip roll", "R knee", "R ankle pitch", "R ankle roll", "torso"]
SHORT = ["LhY", "LhP", "LhR", "Lkn", "LaP", "LaR", "RhY", "RhP", "RhR", "Rkn", "RaP", "RaR", "tor"]
# the Bridge setter (joint_set.py): per-joint slew (x BRIDGE_LEG_SLEW_SCALE 4) and the training model's actuator limits
RATE = np.array([23, 23, 23, 14, 9, 9, 23, 23, 23, 14, 9, 9, 23], float) * 4.0
TAU_LIM = np.array([200, 200, 200, 300, 60, 40, 200, 200, 200, 300, 60, 40, 200], float)
CAP_FRAC = 0.6
ROBOT_TICK = 0.001          # BRIDGE_TICK_HZ default 1000 on the robot (the reconstruction below reproduces its TAU CAP counts)
SIM_TICK = 0.002            # lock-step rig: one setter tick per 2 ms physics frame
PHASES = ["stand", "fwd", "back", "left", "right", "turnL", "turnR", "combined"]
CAP_RE = re.compile(r"TAU CAP binding: joints \[([^\]]*)\] \(ticks \[([^\]]*)\]")


def deploy(walk):
    """the walk policy's deploy.yaml (gains, joint maps, action scale / offset / clip)"""
    import yaml

    class L(yaml.SafeLoader):
        pass
    L.add_multi_constructor("tag:yaml.org,2002:python/", lambda ldr, s, n: None)
    return yaml.load(open(os.path.join(POLICY_DIR, walk, "deploy.yaml")), Loader=L)


def phase5(vx, vy, wz):
    """the command phase (replay_align.phase + 'combined' when two axes are commanded, as replay_openloop.phase5)"""
    if sum(1 for v in (vx, vy, wz) if abs(v) > 1e-6) >= 2:
        return "combined"
    if not (abs(vx) > 1e-6 or abs(vy) > 1e-6 or abs(wz) > 1e-6):
        return "stand"
    ax = max((abs(vx), "x"), (abs(vy), "y"), (abs(wz) * 0.5, "z"))[1]
    return {"x": "fwd" if vx > 0 else "back", "y": "left" if vy > 0 else "right", "z": "turnL" if wz > 0 else "turnR"}[ax]


# ── the robot run on ONE clock ─────────────────────────────────────────────────────────────────────────────────────────────────
def unwrap_ms(ms):
    """CLOCK_MONOTONIC ms mod 100 s -> monotonic ms (the 100 s wraps undone)"""
    ms = np.asarray(ms, np.float64)
    d = np.diff(ms)
    return ms + np.concatenate([[0.0], np.cumsum(np.where(d < -50000.0, 100000.0, 0.0))])


def load_run(bag):
    """the walk part of a robot run on the pc4 monotonic clock, in s since the policy switch:
    ji (t, q, dq, tau, quat, gyro) at the getter's stamps, the targets U[27] at MovementModule's publish stamps, the command
    phases, the policy frames (logged obs + action) and the walk window [t_a, t_b]"""
    B = br.load(os.path.join(BAGS, bag))
    sw = br.find_switch(B)
    t_sw = sw["t"]
    k = "f32/BridgeModule/joint_set_body"
    mb = unwrap_ms(B[k][:, 27])
    off = float(np.median(B[k + "_t"] * 1000.0 - mb))                 # recorder clock - MM clock (the body hop is ~0.03 ms)
    mj = unwrap_ms(B["ji_ts"]) + off                                   # same monotonic clock, same offset; fix the 100 s ambiguity
    mj += np.round((B["ji_t"] * 1000.0 - mj) / 100000.0) * 100000.0
    tj = mj / 1000.0 - t_sw
    o = np.argsort(tj, kind="stable")
    keep = np.concatenate([[True], np.diff(tj[o]) > 1e-6])
    o = o[keep]
    tu = mb / 1000.0 + off / 1000.0 - t_sw
    walk_rows = tu > 0.0                                               # before the switch: the balance's legs + the arm park ramp
    cmd_t = B["cmd_t"] - t_sw
    pio_t = B["pio_t"] - t_sw
    w = B["pio_w"]
    pm = (pio_t > 0.0) & (w == w[-1])
    R = {"bag": bag, "walk": sw["walk"], "B": B, "t_sw": t_sw,
         "t": tj[o], "q": B["ji_q"][o].astype(np.float64), "dq": B["ji_dq"][o].astype(np.float64),
         "tau": B["ji_tau"][o].astype(np.float64), "quat": B["ji_quat"][o].astype(np.float64),
         "gyro": B["ji_gyro"][o].astype(np.float64), "acc": B["ji_acc"][o].astype(np.float64), "ji_hop_ms": float(np.median(B["ji_t"][o] * 1000.0 - mj[o])),
         "tu": tu[walk_rows], "U": B[k][walk_rows, :27].astype(np.float64), "obs_age_ms": B[k][walk_rows, 28].astype(np.float64),
         "cmd_t": cmd_t, "cmd": B["cmd"][:, [0, 1, 3]].astype(np.float64),   # vx, vy, wz as the user commanded it (before the yaw-hold)
         "pio_t": pio_t[pm], "obs": B["pio"][pm, 1:1 + (w[-1] - 28)].astype(np.float64), "act": B["pio"][pm, w[-1] - 27:].astype(np.float64)}
    # the walk window: from 1 s after the switch to 1 s after the last commanded segment of the replay plan (the span the closed-loop
    # sim replays; the plan's 15 s standing tail is left out: two runs end in an operator stop there), cut 1 s before a fall
    plan = json.load(open(os.path.join(br.tab_dir_of(os.path.join(BAGS, bag)), "replay_plan.json")))
    moving = [s for s in plan["segments"] if s["vx"] or s["vy"] or s["wz"]]
    t_cmd_end = max(s["t0"] + s["dur"] for s in moving)
    roll, pitch = br.lean_of(R["quat"])
    fall = R["t"][(R["t"] > 0) & ((np.abs(roll) > 15.0) | (np.abs(pitch) > 15.0))]
    R["t_a"] = 1.0
    R["t_b"] = float(min(R["tu"][-1] - 0.1, t_cmd_end + 1.0, plan["duration"], (fall[0] - 1.0) if len(fall) else np.inf))
    R["plan"], R["t_cmd_end"], R["t_fall"] = plan, t_cmd_end, (float(fall[0]) if len(fall) else None)
    return R


def phase_at(R, t):
    i = np.clip(np.searchsorted(R["cmd_t"], t, side="right") - 1, 0, len(R["cmd_t"]) - 1)
    c = R["cmd"][i]
    return np.array([phase5(*r) for r in c])


# ── the Bridge setter, rebuilt ────────────────────────────────────────────────────────────────────────────────────────────────
def bridge_wire(R, kp, dt=ROBOT_TICK):
    """the setter's wire command for joints 0..12 on a dt grid over the walk window: hold the newest target, slew, clamp into
    q +- w with the measured q of that tick. -> tg, cur (slewed, before the cap), wire (sent), bind (cap active), qg"""
    win = CAP_FRAC * TAU_LIM / kp[:13]
    tg = np.arange(R["t_a"], R["t_b"], dt)
    qg = np.stack([np.interp(tg, R["t"], R["q"][:, j]) for j in range(13)], axis=1)
    i = np.clip(np.searchsorted(R["tu"], tg, side="right") - 1, 0, len(R["tu"]) - 1)
    Ug = R["U"][i, :13]
    cur = np.empty_like(Ug)
    c = Ug[0].copy()
    step = RATE * dt
    for n in range(len(tg)):
        c += np.clip(Ug[n] - c, -step, step)
        cur[n] = c
    wire = np.clip(cur, qg - win, qg + win)
    return tg, cur, wire, np.abs(cur - qg) > win, qg


SIMT_RE = re.compile(r"\((?:t=|sim_t )([\d.]+)\)")
ACTIVE_RE = re.compile(r"STAIRS: (\S+) active at t=([\d.]+)")


def sim_cap_ticks(logfile, walk, t_a, t_b):
    """per-joint TAU CAP tick totals of a lock-step rig's Bridge log over replay time [t_a, t_b] (s since the walk policy took over).
    The rig prints the tick counts once per WALL second; each line is placed at the newest sim time printed before it (the homing
    driver's '(t=..)' / '(sim_t ..)' lines, every segment and every 10 s), replay t = sim t - the walk's 'active at t='."""
    tot = np.zeros(13, int)
    t0, t_now = None, None
    for line in open(logfile, errors="replace"):
        a = ACTIVE_RE.search(line)
        if a and a.group(1) == walk:
            t0 = float(a.group(2))
        m = SIMT_RE.search(line)
        if m:
            t_now = float(m.group(1))
        c = CAP_RE.search(line)
        if c and t0 is not None and t_now is not None and t_a <= t_now - t0 <= t_b:
            for j, n in zip(c.group(1).split(","), c.group(2).split(",")):
                if int(j) < 13:
                    tot[int(j)] += int(n)
    return tot


# ── the PD-law fit ────────────────────────────────────────────────────────────────────────────────────────────────────────────
def fit_pd(t, q, dq, tau, tg, wire, sel, lags_ms):
    """tau_est = kp_eff (wire(t - L) - q) - kd_eff dq + F sign(dq) + c, least squares per L, the L of the smallest residual.
    sign(dq) uses a 0.05 rad/s dead zone (below it the velocity sign is noise)."""
    best = None
    s = np.where(np.abs(dq) > 0.05, np.sign(dq), 0.0)
    for L in lags_ms:
        w = np.interp(t - L / 1000.0, tg, wire)
        X = np.stack([w - q, -dq, s, np.ones_like(q)], axis=1)[sel]
        y = tau[sel]
        coef, *_ = np.linalg.lstsq(X, y, rcond=None)
        r = y - X @ coef
        sse = float(r @ r)
        if best is None or sse < best[0]:
            best = (sse, float(L), coef, r)
    sse, L, coef, r = best
    y = tau[sel]
    return {"lag_ms": L, "kp_eff": float(coef[0]), "kd_eff": float(coef[1]), "F_sign": float(coef[2]), "c": float(coef[3]),
            "r2": 1.0 - sse / float(((y - y.mean()) ** 2).sum()), "rms_res": float(np.sqrt(np.mean(r ** 2))),
            "tau_rms": float(y.std()), "n": int(sel.sum())}


def lag_split(t, q, v, tau, tg, wire, sel, L1s=np.arange(4.0, 14.01, 0.5), L2s=np.arange(-14.0, 6.01, 1.0)):
    """is the delay on the COMMAND path or a filter on tau_est? tau_est = a wire(t - L1) - a' q(t - L2) - b v(t - L2) + c with
    separate lags: a pure transport delay of the command gives L1 ~ 8.5 ms with L2 ~ 0; a low-pass on the reported torque would
    delay BOTH terms alike (L2 ~ L1)"""
    best = None
    y = tau[sel]
    for L1 in L1s:
        w = np.interp(t[sel] - L1 / 1000.0, tg, wire)
        for L2 in L2s:
            qq = np.interp(t[sel] - L2 / 1000.0, t, q)
            vv = np.interp(t[sel] - L2 / 1000.0, t, v)
            X = np.stack([w, -qq, -vv, np.ones_like(qq)], axis=1)
            coef, *_ = np.linalg.lstsq(X, y, rcond=None)
            r = y - X @ coef
            if best is None or r @ r < best[0]:
                best = (float(r @ r), float(L1), float(L2), coef)
    return {"L1_wire_ms": best[1], "L2_q_ms": best[2], "a_over_a2": float(best[3][0] / best[3][1]), "rms": float(np.sqrt(best[0] / sel.sum()))}


def q_rate(t, q, dt=0.001, taps=5):
    """d/dt of q at the samples t: q resampled at 1 kHz, central difference, a 5 ms moving average"""
    g = np.arange(t[0], t[-1], dt)
    out = np.empty_like(q)
    k = np.ones(taps) / taps
    for j in range(q.shape[1]):
        v = np.convolve(np.gradient(np.interp(g, t, q[:, j]), dt), k, mode="same")
        out[:, j] = np.interp(t, g, v)
    return out


def feet_heights(R, hz=100.0):
    """per-foot lowest sole height relative to the lower foot (m) at the ji samples, FK of the rig's MJCF with the IMU attitude"""
    import replay_robot as rr
    kin = rr.Kin()
    tt = np.arange(R["t_a"], R["t_b"], 1.0 / hz)
    q = np.stack([np.interp(tt, R["t"], R["q"][:, j]) for j in range(27)], axis=1)
    qi = R["quat"] * np.sign(np.sum(R["quat"] * R["quat"][0], axis=1))[:, None]
    quat = np.stack([np.interp(tt, R["t"], qi[:, k]) for k in range(4)], axis=1)
    quat /= np.linalg.norm(quat, axis=1)[:, None]
    quat = rr.qmul(quat, rr.qz(-q[:, 12]))                          # torso IMU -> pelvis
    z = np.array([[f[0] for f in kin.feet(quat[k], q[k])] for k in range(len(tt))])
    z -= z.min(axis=1, keepdims=True)
    return tt, z


def robot_cmd(args):
    os.makedirs(OUT, exist_ok=True)
    tags = args.tags or list(RUNS)
    for tag in tags:
        bag, cl, _ = RUNS[tag]
        R = load_run(bag)
        D = deploy(R["walk"])
        kp, kd = np.array(D["stiffness"][:13], float), np.array(D["damping"][:13], float)
        tg, cur, wire, bind, qg = bridge_wire(R, kp)
        t = R["t"]
        inwin = (t > R["t_a"] + 0.05) & (t < R["t_b"] - 0.05)
        dqdt = q_rate(t, R["q"][:, :13])
        # stance / swing per leg from the feet heights (swing: that sole > 2 cm above the other)
        th, zf = feet_heights(R)
        swing = np.stack([np.interp(t, th, zf[:, f]) > 0.02 for f in range(2)], axis=1)
        swing_g = np.stack([np.interp(tg, th, zf[:, f]) > 0.02 for f in range(2)], axis=1)
        ph_g = phase_at(R, tg)
        log = os.path.join(br.tab_dir_of(os.path.join(BAGS, bag)), "BridgeModule.log")
        # the robot's log has no POLICY SWITCH line: count from the first TAU CAP line after the switch's tab time instead
        tsw_tab = br.tab_events(br.tab_dir_of(os.path.join(BAGS, bag)))[0]
        robot_log = robot_log_ticks(log, tsw_tab[0] + R["t_a"] if tsw_tab else None, tsw_tab[0] + R["t_b"] if tsw_tab else None)
        sim_log = sim_cap_ticks(os.path.join(REPLAY, cl, "rig.log"), R["walk"], R["t_a"], R["t_b"])
        out = {"tag": tag, "bag": bag, "walk": R["walk"], "sim_replay": cl, "kp": kp.tolist(), "kd": kd.tolist(),
               "walk_s": float(R["t_b"] - R["t_a"]), "t_a": R["t_a"], "t_b": R["t_b"], "t_cmd_end": R["t_cmd_end"], "t_fall": R["t_fall"], "ji_hz": float(1.0 / np.median(np.diff(t))), "ji_hop_ms": R["ji_hop_ms"],
               "obs_age_ms_median": float(np.median(R["obs_age_ms"])),
               "bind_ticks_rebuilt": bind.sum(axis=0).tolist(), "bind_ticks_robot_log": robot_log.tolist(),
               "bind_ticks_sim_log": sim_log.tolist(), "joints": []}
        lags = np.arange(0.0, 25.01, 0.5)
        for j in range(13):
            leg = 0 if j < 6 else (1 if j < 12 else None)
            res = {"j": j, "name": NAMES[j], "kp": float(kp[j]), "kd": float(kd[j])}
            # the velocity the firmware damps with: the reported dq (M107 hips / knees: ~6 ms late and noisy, which biases kd_eff
            # low) or d/dt of the reported q; keep the one with the smaller residual
            fits = {v: fit_pd(t, R["q"][:, j], V[:, j], R["tau"][:, j], tg, wire[:, j], inwin, lags) for v, V in
                    (("dq", R["dq"]), ("dqdt", dqdt))}
            vbest = min(fits, key=lambda v: fits[v]["rms_res"])
            V = R["dq"] if vbest == "dq" else dqdt
            res["vel"] = vbest
            if j in (2, 8, 5, 11, 3, 9):
                sub = inwin & (np.arange(len(t)) % 3 == 0)                  # every 3rd sample: the 2-D scan stays cheap
                res["lag_split"] = lag_split(t, R["q"][:, j], V[:, j], R["tau"][:, j], tg, wire[:, j], sub)
            res["all"] = fits[vbest]
            res["all_dq_reported"] = fits["dq"]
            if leg is not None:
                res["swing"] = fit_pd(t, R["q"][:, j], V[:, j], R["tau"][:, j], tg, wire[:, j], inwin & swing[:, leg], lags)
                res["stance"] = fit_pd(t, R["q"][:, j], V[:, j], R["tau"][:, j], tg, wire[:, j], inwin & ~swing[:, leg], lags)
            e = cur[:, j] - qg[:, j]
            win = CAP_FRAC * TAU_LIM[j] / kp[j]
            res["bind_share"] = float(bind[:, j].mean())
            res["bind_share_swing"] = float(bind[swing_g[:, leg], j].mean()) if leg is not None and swing_g[:, leg].any() else None
            res["bind_frac_in_swing"] = float(swing_g[bind[:, j], leg].mean()) if leg is not None and bind[:, j].any() else None
            res["bind_sign_pos"] = float((e[bind[:, j]] > 0).mean()) if bind[:, j].any() else None
            res["err_p99"] = float(np.percentile(np.abs(e), 99))
            res["err_p999"] = float(np.percentile(np.abs(e), 99.9))
            res["excess_nm_p99_when_bound"] = float(np.percentile((np.abs(e[bind[:, j]]) - win) * kp[j], 99)) if bind[:, j].any() else 0.0
            res["bind_share_phase"] = {p: float(bind[ph_g == p, j].mean()) for p in PHASES if (ph_g == p).sum() > 100}
            res["tau_p99"] = float(np.percentile(np.abs(R["tau"][inwin, j]), 99))
            res["cap_events"] = cap_events(tg, cur[:, j], qg[:, j], bind[:, j], kp[j], CAP_FRAC * TAU_LIM[j])
            out["joints"].append(res)
            a = res["all"]
            print(f"[{tag}] {SHORT[j]:4s} {res['vel']:4s} L {a['lag_ms']:4.1f} ms  kp {a['kp_eff'] / kp[j]:.3f}  kd {a['kd_eff'] / kd[j]:.2f}  F {a['F_sign']:+.2f}"
                  f"  c {a['c']:+.2f}  R2 {a['r2']:.4f}  rms {a['rms_res']:.2f} Nm  bind {100 * res['bind_share']:.2f}%"
                  f"  ticks rebuilt {bind[:, j].sum()} log {robot_log[j]} sim {sim_log[j]}", flush=True)
        json.dump(out, open(os.path.join(OUT, f"robot_{tag}.json"), "w"), indent=1)


def cap_events(tg, cur, q, bind, kp, cap):
    """the binding episodes of one joint: count, duration, the torque the cap removed (kp |cur - q| - cap) and its impulse,
    as a share of the joint's whole PD-torque impulse kp |cur - q| over the walk"""
    if not bind.any():
        return {"n": 0}
    dt = tg[1] - tg[0]
    e = np.diff(np.concatenate([[0], bind.astype(int), [0]]))
    a, b = np.nonzero(e == 1)[0], np.nonzero(e == -1)[0]
    lost = np.where(bind, kp * np.abs(cur - q) - cap, 0.0)
    imp = np.array([lost[i:k].sum() * dt for i, k in zip(a, b)])
    return {"n": int(len(a)), "dur_ms_median": float(np.median(b - a) * dt * 1e3), "dur_ms_max": float((b - a).max() * dt * 1e3),
            "excess_nm_max": float(lost.max()), "lost_impulse_nms_total": float(imp.sum()),
            "lost_share_of_pd_impulse": float(lost.sum() / (kp * np.abs(cur - q)).sum())}


TLOG = re.compile(r"^(\d\d):(\d\d):(\d\d)\.(\d+) ")


def robot_log_ticks(logfile, t_from, t_to):
    """the robot Bridge log's TAU CAP tick totals over a span of the tab clock (s of the day; the walk window mapped through the
    MovementModule's POLICY SWITCH line; a line counts the second BEFORE it)"""
    tot = np.zeros(13, int)
    for line in open(logfile, errors="replace"):
        m = TLOG.match(line)
        if not m or (t_from is not None and not (t_from + 1.0 <= br.tsec(m) <= t_to + 1.0)):
            continue
        c = CAP_RE.search(line)
        if c:
            for j, n in zip(c.group(1).split(","), c.group(2).split(",")):
                if int(j) < 13:
                    tot[int(j)] += int(n)
    return tot


# ── the demand side: what the policy asks for, robot vs sim ───────────────────────────────────────────────────────────────
class Policy:
    """the walk policy's ONNX + its deploy.yaml obs / action contract (MovementModule policy_contract.py, history 1 terms only)"""

    def __init__(self, walk):
        import onnxruntime as ort
        D = deploy(walk)
        O = D["observations"]
        assert list(O) == ["base_ang_vel", "projected_gravity", "joint_pos_rel", "joint_vel_rel", "last_action", "velocity_commands"], list(O)
        assert all((O[k].get("history_length") or 1) == 1 for k in O)
        jmap = np.array(D["joint_ids_map"])
        ids = np.array(O["joint_pos_rel"]["params"]["asset_cfg"]["joint_ids"])
        self.obs_sdk = jmap[ids]                                       # obs slot -> SDK joint
        self.default = np.array(D["default_joint_pos"], float)[ids]
        A = D["actions"]["JointPositionAction"]
        self.act_sdk = jmap[np.array(A["joint_ids"])]                   # action slot -> SDK joint
        self.scale, self.offset = np.array(A["scale"], float), np.array(A["offset"], float)
        so = ort.SessionOptions()
        so.intra_op_num_threads, so.inter_op_num_threads = 1, 1
        self.sess = ort.InferenceSession(os.path.join(POLICY_DIR, walk, "policy.onnx"), so, providers=["CPUExecutionProvider"])
        self.iname = self.sess.get_inputs()[0].name

    def act(self, o):
        return self.sess.run(None, {self.iname: o[None].astype(np.float32)})[0][0].astype(np.float64)

    def obs(self, gyro, grav, q_sdk, dq_sdk, last, cmd):
        return np.concatenate([np.clip(gyro, -15, 15) * 0.2, np.clip(grav, -1.5, 1.5), np.clip(q_sdk[self.obs_sdk] - self.default, -6.3, 6.3),
                               np.clip(dq_sdk[self.obs_sdk], -60, 60) * 0.05, np.clip(last, -20, 20), cmd])

    def rollout(self, t, quat_torso, q_sdk, cmd):
        """the actions of a run rebuilt from its state at the policy frames ONLY (what a sim state.bin holds): gyro = the torso
        attitude's finite difference, joint velocity = q's finite difference, last action = the previous rebuilt action"""
        qc = quat_torso * np.sign(np.sum(quat_torso * quat_torso[0], axis=1))[:, None]
        grav = br.proj_gravity(qc)
        dt = np.diff(t)
        rel = qmul(qconj(qc[:-1]), qc[1:])
        rel *= np.sign(rel[:, :1])
        gyro = np.vstack([np.zeros((1, 3)), 2.0 * rel[:, 1:] / dt[:, None]])
        dq = np.vstack([np.zeros((1, 27)), np.diff(q_sdk, axis=0) / dt[:, None]])
        last = np.zeros(27)
        out = np.empty((len(t), 27))
        for n in range(len(t)):
            last = self.act(self.obs(gyro[n], grav[n], q_sdk[n], dq[n], last, cmd[n]))
            out[n] = last
        return out


def qconj(q):
    return q * np.array([1.0, -1.0, -1.0, -1.0])


def qmul(a, b):
    w1, x1, y1, z1 = a.T
    w2, x2, y2, z2 = b.T
    return np.stack([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2], axis=1)


def qz(a):
    return np.stack([np.cos(a / 2), np.zeros_like(a), np.zeros_like(a), np.sin(a / 2)], axis=1)


def plan_cmd(plan, t):
    """the plan's user command (vx, vy, wz) at replay times t"""
    segs = plan["segments"]
    t0 = np.array([s["t0"] for s in segs])
    i = np.clip(np.searchsorted(t0, t, side="right") - 1, 0, len(segs) - 1)
    return np.array([[segs[k]["vx"], segs[k]["vy"], segs[k]["wz"]] for k in i])


DEMAND_J = {"hip roll": (2, 8), "ankle roll": (5, 11), "hip pitch": (1, 7), "knee": (3, 9), "ankle pitch": (4, 10), "hip yaw": (0, 6)}


def demand_stats(t, ph, U, Q, roll, win):
    """per phase and joint pair: the target (rad, SDK), its offset from the measured angle, the frame share past the cap window"""
    res = {}
    for p in ["all"] + PHASES:
        m = (ph != "") if p == "all" else (ph == p)
        if m.sum() < 25:
            continue
        r = {"n": int(m.sum()), "roll_mean": float(roll[m].mean()), "roll_abs_p95": float(np.percentile(np.abs(roll[m]), 95))}
        for name, (jl, jr) in DEMAND_J.items():
            for side, j in (("L", jl), ("R", jr)):
                u, q = U[m, j], Q[m, j]
                e = u - q
                r[f"{name} {side}"] = {"u_mean": float(u.mean()), "u_std": float(u.std()), "u_p5": float(np.percentile(u, 5)),
                                        "u_p95": float(np.percentile(u, 95)), "u_abs_p99": float(np.percentile(np.abs(u), 99)),
                                        "q_mean": float(q.mean()), "q_std": float(q.std()), "e_abs_p95": float(np.percentile(np.abs(e), 95)),
                                        "e_abs_p99": float(np.percentile(np.abs(e), 99)), "past_cap": float((np.abs(e) > win[j]).mean())}
        res[p] = r
    return res


def support_of(quat_pelvis, q):
    """per frame: 'L' (left single support: the right sole > 1.5 cm above the left), 'R', or 'D' (double), by FK of the rig's MJCF"""
    import replay_robot as rr
    kin = rr.Kin()
    z = np.array([[f[0] for f in kin.feet(quat_pelvis[k], q[k])] for k in range(len(q))])
    dz = z[:, 1] - z[:, 0]                                             # right minus left sole height
    return np.where(dz > 0.015, "L", np.where(dz < -0.015, "R", "D"))


def support_split(ph, sup, U, Q, kp):
    """mean PD torque kp (target - angle) of the roll joints per command phase x support state"""
    out = {}
    for p in ("stand", "left", "right", "fwd", "turnL", "turnR", "combined", "back"):
        for s_ in ("L", "D", "R"):
            m = (ph == p) & (sup == s_)
            if m.sum() < 10:
                continue
            out[f"{p}/{s_}"] = {"n": int(m.sum()), **{SHORT[j]: float(kp[j] * (U[m, j] - Q[m, j]).mean()) for j in (2, 8, 5, 11)}}
    return out


def demand_cmd(args):
    import replay_align as ra
    os.makedirs(OUT, exist_ok=True)
    tags = args.tags or [k for k, v in RUNS.items() if v[2]]
    for tag in tags:
        bag, _, st = RUNS[tag]
        R = load_run(bag)
        pol = Policy(R["walk"])
        kp = np.array(deploy(R["walk"])["stiffness"][:13], float)
        win = np.concatenate([CAP_FRAC * TAU_LIM / kp, np.full(14, np.inf)])
        tw = (R["pio_t"] > R["t_a"]) & (R["pio_t"] < R["t_b"])
        # robot, logged: the policy's own obs -> its action, the targets it sent
        t = R["pio_t"]
        obs, act = R["obs"], R["act"]
        q_rob = np.zeros((len(t), 27))
        q_rob[:, pol.obs_sdk] = obs[:, 6:33] + pol.default
        grav = obs[:, 3:6]
        roll_rob = np.degrees(np.arcsin(np.clip(-grav[:, 1], -1, 1)))
        U_log = np.zeros((len(t), 27))
        U_log[:, pol.act_sdk] = act * pol.scale + pol.offset
        # robot, rebuilt the sim's way: the matched ji attitude (torso IMU), q at the frames, finite differences, the user command
        qi = R["quat"] * np.sign(np.sum(R["quat"] * R["quat"][0], axis=1))[:, None]
        j_of = np.clip(np.searchsorted(R["t"], t), 1, len(R["t"]) - 1)
        # the frame's state sample: the ji sample whose q equals the obs q (searched a few samples back from the publish time)
        best = []
        for n, j0 in enumerate(j_of):
            c = np.arange(max(0, j0 - 8), min(len(R["t"]), j0 + 2))
            best.append(c[np.argmin(np.abs(R["q"][c][:, pol.obs_sdk] - q_rob[n, pol.obs_sdk]).max(axis=1))])
        best = np.array(best)
        cmd_u = R["cmd"][np.clip(np.searchsorted(R["cmd_t"], t, side="right") - 1, 0, len(R["cmd_t"]) - 1)]
        A_rb = pol.rollout(t, qi[best], R["q"][best], cmd_u)
        U_rb = np.zeros_like(U_log)
        U_rb[:, pol.act_sdk] = A_rb * pol.scale + pol.offset
        ph = np.array([phase5(*c) for c in cmd_u])
        ok = tw & (t > 1.0)
        fid = {SHORT[j]: {"r": float(np.corrcoef(U_rb[ok, j], U_log[ok, j])[0, 1]), "std_ratio": float(U_rb[ok, j].std() / U_log[ok, j].std())}
               for j in (2, 8, 5, 11, 3, 9, 1, 7)}
        out = {"tag": tag, "walk": R["walk"], "t_a": R["t_a"], "t_b": R["t_b"], "rebuild_fidelity_robot": fid,
               "robot_logged": demand_stats(t[ok], ph[ok], U_log[ok], q_rob[ok], roll_rob[ok], win),
               "robot_rebuilt": demand_stats(t[ok], ph[ok], U_rb[ok], q_rob[ok], roll_rob[ok], win)}
        # lean sensitivity of the roll actions on the robot's own frames: d target / d (observed roll), 1 deg of right-side-down roll
        sens = []
        for n in np.nonzero(ok)[0][::10]:
            o = obs[n].copy()
            a0 = pol.act(o)
            o2 = o.copy()
            r0 = math.asin(max(-1.0, min(1.0, -o[4])))
            o2[4] = -math.sin(r0 + math.radians(1.0))
            sens.append((pol.act(o2) - a0) * pol.scale)
        sens = np.array(sens)
        out["sens_per_deg_roll"] = {SHORT[pol.act_sdk[i]]: float(sens[:, i].mean()) for i in range(27) if pol.act_sdk[i] < 13}
        # sim: the closed-loop replay's state.bin, rebuilt the same way
        if st:
            rep = ra.load_replay(os.path.join(REPLAY, st))
            ts, Qs, info = ra.load_state(rep)
            m = (ts > -0.5) & (ts < R["t_b"] + 0.5)
            ts, Qs = ts[m], Qs[m]
            qs = Qs[:, 7:34]
            quat_t = qmul(Qs[:, 3:7], qz(qs[:, 12]))                    # pelvis -> torso (the IMU's body)
            cmd_s = plan_cmd(R["plan"], ts)
            A_s = pol.rollout(ts, quat_t, qs, cmd_s)
            U_s = np.zeros((len(ts), 27))
            U_s[:, pol.act_sdk] = A_s * pol.scale + pol.offset
            g_s = br.proj_gravity(quat_t)
            roll_s = np.degrees(np.arcsin(np.clip(-g_s[:, 1], -1, 1)))
            ph_s = np.array([phase5(*c) for c in cmd_s])
            oks = (ts > R["t_a"]) & (ts < R["t_b"])
            out["sim_rebuilt"] = demand_stats(ts[oks], ph_s[oks], U_s[oks], qs[oks], roll_s[oks], win)
            out["sim_state"] = {"dir": st, "clock": info}
            np.savez_compressed(os.path.join(OUT, f"demand_{tag}.npz"), t_rob=t[ok], U_log=U_log[ok], U_rb=U_rb[ok], q_rob=q_rob[ok],
                                roll_rob=roll_rob[ok], ph_rob=ph[ok], t_sim=ts[oks], U_sim=U_s[oks], q_sim=qs[oks], roll_sim=roll_s[oks], ph_sim=ph_s[oks])
        # where the roll torque goes: per support state (robot attitude: the frame's torso IMU -> pelvis)
        qp_rob = qmul(qi[best], qz(-R["q"][best, 12]))
        out["support_robot"] = support_split(ph[ok], support_of(qp_rob[ok], R["q"][best][ok]), U_log[ok], q_rob[ok], kp)
        if st:
            out["support_sim"] = support_split(ph_s[oks], support_of(Qs[oks, 3:7], qs[oks]), U_s[oks], qs[oks], kp)
        json.dump(out, open(os.path.join(OUT, f"demand_{tag}.json"), "w"), indent=1)
        a, b, c = out["robot_logged"]["all"], out["robot_rebuilt"]["all"], out.get("sim_rebuilt", {}).get("all")
        for k in ("hip roll L", "hip roll R", "ankle roll L", "ankle roll R"):
            print(f"[{tag}] {k:13s} u std  robot {a[k]['u_std']:.3f} rebuilt {b[k]['u_std']:.3f} sim {c[k]['u_std'] if c else float('nan'):.3f}"
                  f" | |u-q| p99 {a[k]['e_abs_p99']:.3f} / {b[k]['e_abs_p99']:.3f} / {c[k]['e_abs_p99'] if c else float('nan'):.3f}"
                  f" | past cap {100 * a[k]['past_cap']:.2f}% / {100 * b[k]['past_cap']:.2f}% / {100 * c[k]['past_cap'] if c else float('nan'):.2f}%", flush=True)
        print(f"[{tag}] rebuild fidelity on the robot: " + " ".join(f"{k} r {v['r']:.3f} sd {v['std_ratio']:.2f}" for k, v in fid.items()))


# ── the open-loop check: the rig's MJCF driven by the ROBOT's commands from the ROBOT's state ───────────────────────────────
# a sim actuator variant: extra wire delay (frames of 2 ms on top of the rig's 2), per-joint output-torque scale (both kp and kd
# terms, i.e. the motor's torque per reported torque), per-joint kd scale, per-joint frictionloss / damping (MJCF dof params)
_HK = (0, 1, 2, 3, 6, 7, 8, 9)          # the M107 joints: hips + knees
_AN = (4, 5, 10, 11)                    # the ankles (N7520 pair through the ankle linkage, PR mode)
OL_CONFIGS = {
    "base":        {},
    "delay+2":     {"delay": 4},
    "delay+4":     {"delay": 6},
    "kd0.8":       {"kd_scale": {j: 0.8 for j in _HK} | {5: 0.75, 11: 0.75}},
    "hR0.8":       {"tq_scale": {2: 0.8, 8: 0.8}},
    "aR0.8":       {"tq_scale": {5: 0.8, 11: 0.8}},
    "legs0.9":     {"tq_scale": {j: 0.9 for j in range(12)}},
    "hRfric3":     {"fric": {2: 3.0, 8: 3.0}},
    "hRfric8":     {"fric": {2: 8.0, 8: 8.0}},
    "hRfric15":    {"fric": {2: 15.0, 8: 15.0}},
    "hRdamp10":    {"damp": {2: 10.0, 8: 10.0}},
    "aRfric2":     {"fric": {5: 2.0, 11: 2.0}},
    "legsfric3":   {"fric": {j: 3.0 for j in _HK} | {j: 1.0 for j in _AN}},
    "legsfric6":   {"fric": {j: 6.0 for j in _HK} | {j: 2.0 for j in _AN}},
    "robotlike":   {"delay": 6, "kd_scale": {j: 0.8 for j in _HK} | {5: 0.75, 11: 0.75}, "fric": {j: 3.0 for j in _HK} | {j: 1.0 for j in _AN}},
    "legsfric10":  {"fric": {j: 10.0 for j in _HK} | {j: 3.0 for j in _AN}},
    "legsdamp5":   {"damp": {j: 5.0 for j in _HK} | {j: 1.5 for j in _AN}},
    "fric6damp5":  {"fric": {j: 6.0 for j in _HK} | {j: 2.0 for j in _AN}, "damp": {j: 5.0 for j in _HK} | {j: 1.5 for j in _AN}},
    "fric6delay4": {"delay": 6, "fric": {j: 6.0 for j in _HK} | {j: 2.0 for j in _AN}},
    "hipsfric6":   {"fric": {j: 6.0 for j in (0, 1, 2, 6, 7, 8)}},
    "kneefric6":   {"fric": {3: 6.0, 9: 6.0}},
    "anklefric2":  {"fric": {j: 2.0 for j in _AN}},
    "nocap":       {"cap_scale": 100.0},
    # 2026-11-25: friction that GROWS WITH THE LOAD (gear loss), tau_link = tau - eff |tau| tanh(dq / 0.05): the gear takes a share
    # eff of the transmitted torque, against the motion. Worked: eff 0.2, a stance hip carrying 80 Nm while moving -> 16 Nm lost;
    # the same hip swinging at 10 Nm -> 2 Nm (which is what the swing identification saw: Coulomb friction <= 2 Nm).
    "effH10":      {"eff": {j: 0.10 for j in (0, 1, 2, 6, 7, 8)}},
    "effH20":      {"eff": {j: 0.20 for j in (0, 1, 2, 6, 7, 8)}},
    "effH30":      {"eff": {j: 0.30 for j in (0, 1, 2, 6, 7, 8)}},
    "effL20":      {"eff": {j: 0.20 for j in range(12)}},
    "effL30":      {"eff": {j: 0.30 for j in range(12)}},
    "effL20fric3": {"eff": {j: 0.20 for j in range(12)}, "fric": {j: 3.0 for j in _HK}},
    "effhR30":     {"eff": {2: 0.30, 8: 0.30}},
    "cap1.0":      {"cap_scale": 1.0 / 0.6},
}
OL_H = (0.05, 0.1, 0.2, 0.3)


def openloop_run(OL, R, wins, cfg, H=0.3):
    """run the windows [t0..] of one actuator config; per window and horizon h: sim - robot of the IMU-equivalent roll / pitch (deg)
    and of the 13 leg joints (rad). The rig's command path: hold the newest target (MovementModule's publish stamp), slew, cap into
    q_sim +- w, a FIFO of `delay` frames (the lock-step rig's SIM_LOCKSTEP_ACT_DELAY_FRAMES = 2), then tau = s (kp (wire - q) - kd dq)."""
    import replay_openloop as rol
    mj, m, d = OL.mj, OL.m, OL.data
    dt = OL.dt
    dofs = OL.dofs
    fr0, dm0 = m.dof_frictionloss[dofs].copy(), m.dof_damping[dofs].copy()
    tq = np.ones(27)
    kds = np.ones(27)
    for j, v in cfg.get("tq_scale", {}).items():
        tq[j] = v
    for j, v in cfg.get("kd_scale", {}).items():
        kds[j] = v
    for j, v in cfg.get("fric", {}).items():
        m.dof_frictionloss[dofs[j]] = v
    for j, v in cfg.get("damp", {}).items():
        m.dof_damping[dofs[j]] = v
    delay = int(cfg.get("delay", 2))
    eff = np.zeros(27)
    for j, v in cfg.get("eff", {}).items():
        eff[j] = v
    cap_win = OL.cap_win * float(cfg.get("cap_scale", 1.0))
    kp_, kd_ = OL.kp, OL.kd * kds
    nH = int(round(H / dt))
    hidx = [int(round(h / dt)) for h in OL_H]
    res = np.full((len(wins), len(OL_H), 2 + 13), np.nan)
    rob_q = lambda t: np.array([np.interp(t, R["t"], R["q"][:, j]) for j in range(13)])
    rob_rp = lambda t: (float(np.interp(t, OL.ts, OL.roll_src)), float(np.interp(t, OL.ts, OL.pitch_src)))
    try:
        for w, t0 in enumerate(wins):
            OL._set_pose(t0, OL.pen)
            tg = t0 + dt * np.arange(nH + 1)
            Cq = rol.hold(OL.cmd_t, OL.cmd_q, tg - 0.0)
            # the setter's slew state at t0 = the robot's own (rebuilt on the 1 kHz grid)
            cur = Cq[0].copy()
            # the wire FIFO holds the commands of the `delay` frames before t0 (the held targets then, clamped at the robot's q)
            pre = rol.hold(OL.cmd_t, OL.cmd_q, t0 - dt * np.arange(delay, 0, -1))
            fifo = [np.concatenate([np.clip(p[:13], d.qpos[7:20] - cap_win, d.qpos[7:20] + cap_win), p[13:]]) for p in pre]
            for n in range(nH + 1):
                q, dq = d.qpos[7:34], d.qvel[6:33]
                cur = cur + np.clip(Cq[n] - cur, -rol.SLEW * dt, rol.SLEW * dt)
                wire = cur.copy()
                wire[:13] = np.clip(wire[:13], q[:13] - cap_win, q[:13] + cap_win)
                fifo.append(wire)
                wq = fifo.pop(0)
                tau = tq * (kp_ * (wq - q) - kd_ * dq)
                tau = tau - eff * np.abs(tau) * np.tanh(dq / 0.05)        # load-dependent gear loss (0 unless the config asks)
                d.ctrl[:] = np.clip(tau, -OL.ctrlrange, OL.ctrlrange)
                if n in hidx:
                    k = hidx.index(n)
                    ro, pi = OL._lean_sim()
                    rr_, rp_ = rob_rp(tg[n])
                    res[w, k, 0], res[w, k, 1] = ro - rr_, pi - rp_
                    res[w, k, 2:] = q[:13] - rob_q(tg[n])
                if n < nH:
                    mj.mj_step(m, d)
    finally:
        m.dof_frictionloss[dofs], m.dof_damping[dofs] = fr0, dm0
    return res


def openloop_cmd(args):
    import replay_openloop as rol
    import replay_robot as rr
    os.makedirs(OUT, exist_ok=True)
    tags = args.tags or ["uni", "enc02", "t58", "t28w"]
    cfgs = args.configs or list(OL_CONFIGS)
    for tag in tags:
        bag = RUNS[tag][0]
        R = load_run(bag)
        Rr = rr.load_robot(os.path.join(BAGS, bag))
        rol.POLICY_DIR = POLICY_DIR                                     # the s5_* policies are not vendored in the rig worktree (same gains)
        OL = rol.OpenLoop(Rr, mode="commands", window=1.0, quiet=True)
        hop = R["ji_hop_ms"] / 1000.0                                   # the robot reference on the getter clock (as load_run)
        OL.ts = OL.ts - hop
        OL.tk = OL.tk - hop
        # a window every `every` s, and every 0.2 s while a sideways / combined command runs (those phases are short)
        wa = np.arange(R["t_a"] + 0.5, R["t_b"] - 0.5, args.every)
        wb = np.arange(R["t_a"] + 0.5, R["t_b"] - 0.5, 0.2)
        wb = wb[np.isin(phase_at(R, wb + 0.15), ["left", "right", "combined"])]
        wins = np.unique(np.round(np.concatenate([wa, wb]), 3))
        ph = phase_at(R, wins + 0.15)
        # swing state of each leg at the window's middle (feet heights, as in robot)
        th, zf = feet_heights(R)
        sw = np.stack([np.interp(wins + 0.15, th, zf[:, f]) > 0.02 for f in range(2)], axis=1)
        out = {"tag": tag, "bag": bag, "walk": R["walk"], "every": args.every, "H": list(OL_H), "wins": wins.tolist(),
               "phase": ph.tolist(), "swing": sw.tolist(), "configs": {}}
        f = os.path.join(OUT, f"openloop_{tag}.json")
        if os.path.exists(f):                                           # keep the configs of an earlier run on the same windows
            old = json.load(open(f))
            if np.allclose(old["wins"], out["wins"]) if len(old["wins"]) == len(out["wins"]) else False:
                out["configs"] = old["configs"]
        import time
        for c in cfgs:
            w0 = time.time()
            res = openloop_run(OL, R, wins, OL_CONFIGS[c])
            out["configs"][c] = {"cfg": {k: ({str(a): b for a, b in v.items()} if isinstance(v, dict) else v) for k, v in OL_CONFIGS[c].items()},
                                 "res": np.round(res, 5).tolist()}
            r3 = res[:, OL_H.index(0.2)]
            right, left = ph == "right", ph == "left"
            print(f"[{tag}] {c:10s} {time.time() - w0:5.1f} s | roll@0.2s mean all {np.nanmean(r3[:, 0]):+.2f} right {np.nanmean(r3[right, 0]):+.2f}"
                  f" left {np.nanmean(r3[left, 0]):+.2f} rms {np.sqrt(np.nanmean(r3[:, 0] ** 2)):.2f} deg | pitch rms {np.sqrt(np.nanmean(r3[:, 1] ** 2)):.2f}"
                  f" | joint rms (mrad) hR {1e3 * np.sqrt(np.nanmean(r3[:, 2 + 2] ** 2)):.0f}/{1e3 * np.sqrt(np.nanmean(r3[:, 2 + 8] ** 2)):.0f}"
                  f" aR {1e3 * np.sqrt(np.nanmean(r3[:, 2 + 5] ** 2)):.0f}/{1e3 * np.sqrt(np.nanmean(r3[:, 2 + 11] ** 2)):.0f}"
                  f" kn {1e3 * np.sqrt(np.nanmean(r3[:, 2 + 3] ** 2)):.0f}/{1e3 * np.sqrt(np.nanmean(r3[:, 2 + 9] ** 2)):.0f}", flush=True)
            json.dump(out, open(os.path.join(OUT, f"openloop_{tag}.json"), "w"))


# ── the swing leg's inverse dynamics: friction and output torque at the joint, from the robot alone ──────────────────────────
def invdyn_run(R, hz=500.0):
    """rigid-body joint torques of the whole H1-2 (the rig's MJCF, contacts / limits / damping / frictionloss OFF, armature kept)
    along the robot's measured motion: q, dq, ddq from a Savitzky-Golay fit (82 ms, cubic; a 30 ms fit leaves ddq noise 2-4x the
    torque signal) of the joint angles, tau_est through the SAME filter (equal bandwidth on both sides of the fit); the pelvis attitude
    from the torso IMU and the waist angle; its angular rate / acceleration from the gyro; its linear acceleration from the IMU's
    specific force (the model's own IMU-site specific force at zero pelvis acceleration subtracted, so lever arms and the waist
    motion come out of the model). Exact for a leg whose foot touches nothing (the swing leg): the tree above it is not needed."""
    import mujoco
    from scipy.signal import savgol_filter
    import replay_robot as rr
    from homing_video_render import ROBOT_XML
    m = mujoco.MjModel.from_xml_path(ROBOT_XML)
    m.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONTACT) | int(mujoco.mjtDisableBit.mjDSBL_CONSTRAINT)
    m.dof_damping[:] = 0.0
    m.dof_frictionloss[:] = 0.0
    d = mujoco.MjData(m)
    site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "imu")
    dt = 1.0 / hz
    tg = np.arange(R["t_a"], R["t_b"], dt)
    sg = lambda x, der: savgol_filter(x, 41, 3, deriv=der, delta=dt, axis=0)
    Q = np.stack([np.interp(tg, R["t"], R["q"][:, j]) for j in range(27)], axis=1)
    q, qd, qdd = sg(Q, 0), sg(Q, 1), sg(Q, 2)
    tau = sg(np.stack([np.interp(tg, R["t"], R["tau"][:, j]) for j in range(27)], axis=1), 0)
    qi = R["quat"] * np.sign(np.sum(R["quat"] * R["quat"][0], axis=1))[:, None]
    quat = np.stack([np.interp(tg, R["t"], qi[:, k]) for k in range(4)], axis=1)
    quat /= np.linalg.norm(quat, axis=1)[:, None]
    qp = rr.qmul(quat, rr.qz(-q[:, 12]))                                 # pelvis attitude
    gyro = sg(np.stack([np.interp(tg, R["t"], R["gyro"][:, k]) for k in range(3)], axis=1), 0)
    c, s_ = np.cos(q[:, 12]), np.sin(q[:, 12])
    wp = np.stack([c * gyro[:, 0] - s_ * gyro[:, 1], s_ * gyro[:, 0] + c * gyro[:, 1], gyro[:, 2] - qd[:, 12]], axis=1)
    ap = sg(wp, 1)
    acc = sg(np.stack([np.interp(tg, R["t"], R["acc"][:, k]) for k in range(3)], axis=1), 0)   # specific force, torso (IMU) frame
    out = np.empty((len(tg), 12))
    res6 = np.zeros(6)
    for n in range(len(tg)):
        d.qpos[0:3] = (0.0, 0.0, 1.0)
        d.qpos[3:7] = qp[n]
        d.qpos[7:34] = q[n]
        d.qvel[0:3] = 0.0
        d.qvel[3:6] = wp[n]
        d.qvel[6:33] = qd[n]
        d.qacc[0:3] = 0.0
        d.qacc[3:6] = ap[n]
        d.qacc[6:33] = qdd[n]
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        mujoco.mj_comVel(m, d)
        mujoco.mj_rnePostConstraint(m, d)
        mujoco.mj_objectAcceleration(m, d, mujoco.mjtObj.mjOBJ_SITE, site, res6, 1)
        Rs = d.site_xmat[site].reshape(3, 3)
        d.qacc[0:3] = Rs @ (acc[n] - res6[3:6])                          # the pelvis acceleration that reproduces the IMU reading
        mujoco.mj_inverse(m, d)
        out[n] = d.qfrc_inverse[6:18]
    return tg, q, qd, tau[:, :12], out


def invdyn_cmd(args):
    os.makedirs(OUT, exist_ok=True)
    tags = args.tags or list(RUNS)
    allres = {}
    for tag in tags:
        bag = RUNS[tag][0]
        R = load_run(bag)
        tg, q, qd, tau, trb = invdyn_run(R)
        th, zf = feet_heights(R)
        z = np.stack([np.interp(tg, th, zf[:, f]) for f in range(2)], axis=1)
        k = int(round(0.02 * 500))
        out = {"tag": tag, "joints": {}}
        for j in range(12):
            leg = 0 if j < 6 else 1
            sw = z[:, leg] > 0.015
            core = sw & np.roll(sw, k) & np.roll(sw, -k)                    # sole 1.5 cm up, 20 ms clear of lift-off and touch-down
            v = qd[core, j]
            sgn = np.where(np.abs(v) > 0.05, np.sign(v), 0.0)
            X = np.stack([trb[core, j], sgn, v, np.ones(core.sum())], axis=1)
            y = tau[core, j]
            coef, *_ = np.linalg.lstsq(X, y, rcond=None)
            r = y - X @ coef
            # the same with the slope held at 1 (the model's torque taken as the truth): friction + viscous + offset only
            X1 = X[:, 1:]
            c1, *_ = np.linalg.lstsq(X1, y - trb[core, j], rcond=None)
            r1 = y - trb[core, j] - X1 @ c1
            # bootstrap over 1 s blocks for the uncertainty of the slope and the friction
            blocks = np.floor(tg[core]).astype(int)
            ub = np.unique(blocks)
            rng = np.random.default_rng(0)
            bs = []
            for _ in range(200):
                pick = rng.choice(ub, len(ub))
                sel = np.concatenate([np.nonzero(blocks == b)[0] for b in pick])
                cb, *_ = np.linalg.lstsq(X[sel], y[sel], rcond=None)
                bs.append(cb)
            bs = np.array(bs)
            out["joints"][SHORT[j]] = {"n": int(core.sum()), "s": float(coef[0]), "F": float(coef[1]), "b": float(coef[2]), "c": float(coef[3]),
                                       "s_ci": [float(x) for x in np.percentile(bs[:, 0], [5, 95])],
                                       "F_ci": [float(x) for x in np.percentile(bs[:, 1], [5, 95])],
                                       "r2": float(1 - (r @ r) / ((y - y.mean()) @ (y - y.mean()))), "rms": float(np.sqrt(np.mean(r ** 2))),
                                       "F_s1": float(c1[0]), "b_s1": float(c1[1]), "c_s1": float(c1[2]), "rms_s1": float(np.sqrt(np.mean(r1 ** 2))),
                                       "tau_rms": float(y.std()), "trb_rms": float(trb[core, j].std())}
            o = out["joints"][SHORT[j]]
            print(f"[{tag}] {SHORT[j]} swing n {o['n']:6d}  tau_est = {o['s']:.3f} [{o['s_ci'][0]:.2f},{o['s_ci'][1]:.2f}] x tau_model"
                  f" + {o['F']:+.2f} [{o['F_ci'][0]:+.2f},{o['F_ci'][1]:+.2f}] sign(dq) + {o['b']:+.2f} dq + {o['c']:+.2f}   R2 {o['r2']:.3f}"
                  f" rms {o['rms']:.2f} (tau rms {o['tau_rms']:.1f}) | slope 1: F {o['F_s1']:+.2f} b {o['b_s1']:+.2f} c {o['c_s1']:+.2f}", flush=True)
        allres[tag] = out
        json.dump(out, open(os.path.join(OUT, f"invdyn_{tag}.json"), "w"), indent=1)


# ── figures + the summary table ───────────────────────────────────────────────────────────────────────────────────────────
C_ROB, C_SIM, INK, INK2, SURF = "#2a78d6", "#eb6834", "#0b0b0b", "#52514e", "#fcfcfb"   # dataviz reference palette slots 1, 2


def _ax_style(ax):
    ax.set_facecolor(SURF)
    for k in ("top", "right"):
        ax.spines[k].set_visible(False)
    for k in ("left", "bottom"):
        ax.spines[k].set_color(INK2)
    ax.tick_params(colors=INK2, labelsize=8)
    ax.yaxis.grid(True, color="#e4e3df", lw=0.6)
    ax.set_axisbelow(True)


def report_cmd(args):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    rob = {t: json.load(open(f)) for t in RUNS for f in [os.path.join(OUT, f"robot_{t}.json")] if os.path.exists(f)}
    dem = {t: json.load(open(f)) for t in RUNS for f in [os.path.join(OUT, f"demand_{t}.json")] if os.path.exists(f)}
    olj = {t: json.load(open(f)) for t in RUNS for f in [os.path.join(OUT, f"openloop_{t}.json")] if os.path.exists(f)}
    summ = {"robot": {}, "cap": {}, "openloop": {}}
    # 1) the PD law per joint over the bags
    for j in range(13):
        v = lambda k: [r["joints"][j]["all"][k] for r in rob.values()]
        summ["robot"][SHORT[j]] = {
            "lag_ms": [min(v("lag_ms")), float(np.median(v("lag_ms"))), max(v("lag_ms"))],
            "kp_ratio": [min(v("kp_eff")) / rob["uni"]["kp"][j], float(np.median(v("kp_eff"))) / rob["uni"]["kp"][j], max(v("kp_eff")) / rob["uni"]["kp"][j]],
            "kd_ratio": [min(v("kd_eff")) / rob["uni"]["kd"][j], float(np.median(v("kd_eff"))) / rob["uni"]["kd"][j], max(v("kd_eff")) / rob["uni"]["kd"][j]],
            "F": [min(v("F_sign")), float(np.median(v("F_sign"))), max(v("F_sign"))], "c": float(np.median(v("c"))),
            "r2": float(np.median(v("r2"))), "rms": float(np.median(v("rms_res"))), "vel": rob["uni"]["joints"][j]["vel"],
            "kd_ratio_dq_reported": float(np.median([r["joints"][j]["all_dq_reported"]["kd_eff"] for r in rob.values()])) / rob["uni"]["kd"][j],
            "lag_swing": float(np.median([r["joints"][j]["swing"]["lag_ms"] for r in rob.values()])) if j < 12 else None,
            "kp_ratio_swing": float(np.median([r["joints"][j]["swing"]["kp_eff"] for r in rob.values()])) / rob["uni"]["kp"][j] if j < 12 else None,
            "kp_ratio_stance": float(np.median([r["joints"][j]["stance"]["kp_eff"] for r in rob.values()])) / rob["uni"]["kp"][j] if j < 12 else None}
    # 2) the cap, robot (1 kHz ticks) vs sim (2 ms ticks), as a share of the walk window
    for t, r in rob.items():
        w = r["walk_s"]
        summ["cap"][t] = {SHORT[j]: {"robot_pct": 100.0 * r["bind_ticks_rebuilt"][j] * ROBOT_TICK / w,
                                     "robot_log_pct": 100.0 * r["bind_ticks_robot_log"][j] * ROBOT_TICK / w,
                                     "sim_pct": 100.0 * r["bind_ticks_sim_log"][j] * SIM_TICK / w,
                                     "in_swing": r["joints"][j]["bind_frac_in_swing"], "sign_pos": r["joints"][j]["bind_sign_pos"],
                                     "lost_share": r["joints"][j]["cap_events"].get("lost_share_of_pd_impulse", 0.0),
                                     "events": r["joints"][j]["cap_events"].get("n", 0),
                                     "dur_ms_median": r["joints"][j]["cap_events"].get("dur_ms_median"),
                                     "excess_nm_max": r["joints"][j]["cap_events"].get("excess_nm_max")} for j in range(13)}
        summ["cap"][t]["walk_s"] = w
    # 3) open loop: per config, pooled over bags, at h = 0.2 s
    k2 = OL_H.index(0.2)
    rms = lambda a: float(np.sqrt(np.nanmean(a ** 2)))

    def ol_metrics(c, bags, k=k2):
        X = np.concatenate([np.array(olj[t]["configs"][c]["res"])[:, k] for t in bags])
        P = np.concatenate([np.array(olj[t]["phase"]) for t in bags])
        return {"n": int(len(X)), "bags": bags, "roll_rms": rms(X[:, 0]), "pitch_rms": rms(X[:, 1]),
                **{f"roll_mean_{p}": float(np.nanmean(X[P == p, 0])) for p in ("stand", "left", "right", "combined", "fwd", "turnL", "turnR") if (P == p).any()},
                **{f"q_rms_{SHORT[j]}": rms(X[:, 2 + j]) for j in range(13)}}
    for c in OL_CONFIGS:
        bags = [t for t, o in olj.items() if c in o["configs"] and "base" in o["configs"]]
        if not bags:
            continue
        summ["openloop"][c] = ol_metrics(c, bags)
        summ["openloop"][c]["base_same_bags"] = ol_metrics("base", bags)
        summ["openloop"][c]["by_horizon"] = {str(h): {"roll_rms": ol_metrics(c, bags, i)["roll_rms"], "pitch_rms": ol_metrics(c, bags, i)["pitch_rms"]}
                                             for i, h in enumerate(OL_H)}
    json.dump(summ, open(os.path.join(OUT, "summary.json"), "w"), indent=1)

    # figure 1: the PD law (one run's trace + the per-joint ratios over the bags)
    R = load_run(RUNS["uni"][0])
    kp = np.array(rob["uni"]["kp"])
    kd = np.array(rob["uni"]["kd"])
    tg, cur, wire, bind, qg = bridge_wire(R, kp)
    j = 2
    jf = rob["uni"]["joints"][j]["all"]
    exc = np.where(bind[:, j], kp[j] * np.abs(cur[:, j] - qg[:, j]), 0.0)
    tc = tg[int(np.argmax(exc))] if bind[:, j].any() else 60.0              # the episode with the largest request over the cap
    m = (R["t"] > tc - 0.6) & (R["t"] < tc + 0.6)
    t = R["t"][m]
    dqdt = q_rate(R["t"], R["q"][:, :13])[m]
    w_l = np.interp(t - jf["lag_ms"] / 1000.0, tg, wire[:, j])
    w_0 = np.interp(t, tg, wire[:, j])
    cur_l = np.interp(t - jf["lag_ms"] / 1000.0, tg, cur[:, j])
    q = R["q"][m, j]
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.0), gridspec_kw={"width_ratios": [1.5, 1]}, facecolor=SURF)
    ax = axs[0]
    _ax_style(ax)
    ax.plot(t - tc, R["tau"][m, j], color=C_ROB, lw=2, label="tau_est (motor)")
    ax.plot(t - tc, kp[j] * (w_l - q) - kd[j] * dqdt[:, j], color=INK, lw=1.2, ls="--", label=f"nominal PD, wire delayed {jf['lag_ms']:.1f} ms")
    ax.plot(t - tc, kp[j] * (w_0 - q) - kd[j] * dqdt[:, j], color=INK2, lw=1, ls=":", label="nominal PD, no delay")
    ax.plot(t - tc, kp[j] * (cur_l - q), color=C_SIM, lw=1.2, label="uncapped kp (target - q)")
    ax.axhline(120, color=INK2, lw=0.8)
    ax.axhline(-120, color=INK2, lw=0.8)
    ax.text(0.28, 126, "cap 120 Nm", color=INK2, fontsize=8)
    ax.set_xlabel("s around a cap episode (enc02_uni 11-24)", color=INK2, fontsize=9)
    ax.set_ylabel("L hip roll torque (Nm)", color=INK2, fontsize=9)
    ax.set_title("tau_est follows the nominal PD law of the capped wire command, 8.5 ms late", color=INK, fontsize=10, loc="left")
    ax.legend(fontsize=8, frameon=False, loc="lower left")
    ax = axs[1]
    _ax_style(ax)
    x = np.arange(12)
    kpr = np.array([summ["robot"][SHORT[i]]["kp_ratio"] for i in range(12)])
    kdr = np.array([summ["robot"][SHORT[i]]["kd_ratio"] for i in range(12)])
    ax.bar(x - 0.2, kpr[:, 1], 0.36, color=C_ROB, label="kp_eff / kp")
    ax.bar(x + 0.2, kdr[:, 1], 0.36, color=C_SIM, label="kd_eff / kd")
    ax.errorbar(x - 0.2, kpr[:, 1], yerr=[kpr[:, 1] - kpr[:, 0], kpr[:, 2] - kpr[:, 1]], fmt="none", ecolor=INK, lw=0.8)
    ax.errorbar(x + 0.2, kdr[:, 1], yerr=[kdr[:, 1] - kdr[:, 0], kdr[:, 2] - kdr[:, 1]], fmt="none", ecolor=INK, lw=0.8)
    ax.axhline(1.0, color=INK2, lw=0.8)
    ax.set_xticks(x)
    ax.set_xticklabels(SHORT[:12], fontsize=7)
    ax.set_ylim(0, 1.5)
    ax.set_title("effective / nominal gain, median + range of 8 runs", color=INK, fontsize=10, loc="left")
    ax.legend(fontsize=8, frameon=False, loc="upper center", ncol=2)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "fig1_pd_law.png"), dpi=130, facecolor=SURF)
    plt.close(fig)

    # figure 2: cap binding share, robot vs sim, the four roll joints per run
    tags = [t for t in RUNS if t in rob]
    fig, axs = plt.subplots(1, 4, figsize=(14, 3.6), sharey=True, facecolor=SURF)
    for ax, jj in zip(axs, (2, 8, 5, 11)):
        _ax_style(ax)
        x = np.arange(len(tags))
        a = [summ["cap"][t][SHORT[jj]]["robot_pct"] for t in tags]
        b = [summ["cap"][t][SHORT[jj]]["sim_pct"] for t in tags]
        ax.bar(x - 0.2, a, 0.36, color=C_ROB, label="robot")
        ax.bar(x + 0.2, b, 0.36, color=C_SIM, label="closed-loop sim")
        ax.set_xticks(x)
        ax.set_xticklabels(tags, fontsize=7, rotation=45)
        ax.set_title(NAMES[jj], color=INK, fontsize=10, loc="left")
    axs[0].set_ylabel("cap binding, % of walking time", color=INK2, fontsize=9)
    axs[0].legend(fontsize=8, frameon=False)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "fig2_cap_share.png"), dpi=130, facecolor=SURF)
    plt.close(fig)

    # figure 3: demand per phase, pooled over the runs with a sim state.bin: mean target and mean angle of the roll joints
    phs = ["stand", "fwd", "back", "left", "right", "turnL", "turnR", "combined"]
    fig, axs = plt.subplots(1, 4, figsize=(15, 3.8), sharey=False, facecolor=SURF)
    for ax, key in zip(axs, ("hip roll L", "hip roll R", "ankle roll L", "ankle roll R")):
        _ax_style(ax)
        for src, col, dx in (("robot_logged", C_ROB, -0.2), ("sim_rebuilt", C_SIM, 0.2)):
            mu, sd, qm = [], [], []
            for p in phs:
                rows = [d[src][p] for d in dem.values() if src in d and p in d[src]]
                n = np.array([r["n"] for r in rows], float)
                if not len(n):
                    mu.append(np.nan); sd.append(np.nan); qm.append(np.nan)
                    continue
                e = np.array([r[key]["u_mean"] - r[key]["q_mean"] for r in rows])
                mu.append(float((n * e).sum() / n.sum()))
                sd.append(float((n * np.array([r[key]["u_std"] for r in rows])).sum() / n.sum()))
            x = np.arange(len(phs)) + dx
            ax.bar(x, mu, 0.36, color=col, label="robot" if col == C_ROB else "sim (rebuilt actions)")
        ax.axhline(0, color=INK2, lw=0.8)
        ax.set_xticks(np.arange(len(phs)))
        ax.set_xticklabels(phs, fontsize=7, rotation=45)
        ax.set_title(f"{key}: mean (target - angle)", color=INK, fontsize=10, loc="left")
    axs[0].set_ylabel("rad (x kp = the mean PD torque)", color=INK2, fontsize=9)
    axs[0].legend(fontsize=8, frameon=False)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "fig3_demand_phase.png"), dpi=130, facecolor=SURF)
    plt.close(fig)

    # figure 4: open-loop actuator variants, pooled: change vs the rig's actuator of the 0.2 s divergence
    cs = [c for c in OL_CONFIGS if c in summ["openloop"]]
    if cs:
        mets = [("roll_rms", "pelvis-equivalent roll rms (deg)"), ("pitch_rms", "pitch rms (deg)"),
                ("q_rms_LhR", "L hip roll q rms (rad)"), ("q_rms_RhR", "R hip roll q rms (rad)"), ("q_rms_LaR", "L ankle roll q rms (rad)")]
        fig, axs = plt.subplots(1, len(mets), figsize=(16, 4.2), sharey=True, facecolor=SURF)
        y = np.arange(len(cs))
        for ax, (k, lab) in zip(axs, mets):
            _ax_style(ax)
            ax.xaxis.grid(True, color="#e4e3df", lw=0.6)
            ax.yaxis.grid(False)
            v = np.array([100.0 * (summ["openloop"][c][k] / summ["openloop"][c]["base_same_bags"][k] - 1.0) for c in cs])
            ax.barh(y, v, 0.6, color=[C_ROB if x <= 0 else "#a3a29d" for x in v])          # blue: closer to the robot, gray: farther
            ax.axvline(0, color=INK2, lw=0.8)
            ax.set_title(lab, color=INK, fontsize=9, loc="left")
            ax.set_xlabel("% vs the rig's actuator", color=INK2, fontsize=8)
        axs[0].set_yticks(y)
        axs[0].set_yticklabels(cs, fontsize=8)
        axs[0].invert_yaxis()
        fig.suptitle("open loop: the robot's commands from the robot's state, sim - robot at 0.2 s (lower = closer to the robot)",
                     color=INK, fontsize=10, x=0.01, ha="left")
        fig.tight_layout()
        fig.savefig(os.path.join(OUT, "fig4_openloop_scan.png"), dpi=130, facecolor=SURF)
        plt.close(fig)
    # the markdown tables of results/ACTUATOR_ID_*.md
    L = []
    L.append("| joint | lag ms (8 runs) | kp_eff/kp | kd_eff/kd (d/dt q) | kd_eff/kd (reported dq) | F in tau_est (Nm) | c (Nm) | R2 | rms (Nm) | cap: robot % of walk (8 runs) | cap: sim % | lag split L1 wire / L2 q (ms) |")
    L.append("|---|---|---|---|---|---|---|---|---|---|---|---|")
    for j in range(13):
        r = summ["robot"][SHORT[j]]
        rp = [summ["cap"][t][SHORT[j]]["robot_pct"] for t in summ["cap"]]
        sp = [summ["cap"][t][SHORT[j]]["sim_pct"] for t in summ["cap"]]
        ls = [rob[t]["joints"][j].get("lag_split") for t in rob]
        ls = [x for x in ls if x]
        lstr = (f"{np.median([x['L1_wire_ms'] for x in ls]):.1f} / {np.median([x['L2_q_ms'] for x in ls]):+.0f}") if ls else "-"
        L.append(f"| {NAMES[j]} | {r['lag_ms'][0]:.1f}-{r['lag_ms'][2]:.1f} | {r['kp_ratio'][1]:.3f} ({r['kp_ratio'][0]:.3f}-{r['kp_ratio'][2]:.3f}) | "
                 f"{r['kd_ratio'][1]:.2f} ({r['kd_ratio'][0]:.2f}-{r['kd_ratio'][2]:.2f}) | {r['kd_ratio_dq_reported']:.2f} | "
                 f"{r['F'][1]:+.2f} ({r['F'][0]:+.2f}..{r['F'][2]:+.2f}) | {r['c']:+.2f} | {r['r2']:.4f} | {r['rms']:.2f} | "
                 f"{np.median(rp):.2f} ({min(rp):.2f}-{max(rp):.2f}) | {np.median(sp):.2f} ({min(sp):.2f}-{max(sp):.2f}) | {lstr} |")
    L.append("")
    L.append("| run | walk s | " + " | ".join(f"{SHORT[j]} robot / sim % (ticks robot log, sim log)" for j in (2, 8, 5, 11, 3, 9)) + " |")
    L.append("|---|---|" + "---|" * 6)
    for t in summ["cap"]:
        c = summ["cap"][t]
        L.append(f"| {t} | {c['walk_s']:.0f} | " + " | ".join(
            f"{c[SHORT[j]]['robot_pct']:.2f} / {c[SHORT[j]]['sim_pct']:.2f} ({rob[t]['bind_ticks_robot_log'][j]}, {rob[t]['bind_ticks_sim_log'][j]})" for j in (2, 8, 5, 11, 3, 9)) + " |")
    L.append("")
    if summ["openloop"]:
        L.append("| sim actuator variant | runs | windows | roll rms deg | pitch rms deg | roll mean, left steps | roll mean, right steps | q rms LhR / RhR mrad | LaR / RaR | Lkn / Rkn | LhP / RhP |")
        L.append("|---|---|---|---|---|---|---|---|---|---|---|")
        for c, v in summ["openloop"].items():
            b = v["base_same_bags"]
            f = lambda k: f"{v[k]:.2f} ({100 * (v[k] / b[k] - 1):+.0f}%)"
            g = lambda a, c_: f"{1e3 * v['q_rms_' + a]:.0f} / {1e3 * v['q_rms_' + c_]:.0f}"
            L.append(f"| {c} | {' '.join(v['bags'])} | {v['n']} | {f('roll_rms')} | {f('pitch_rms')} | {v.get('roll_mean_left', float('nan')):+.2f} | "
                     f"{v.get('roll_mean_right', float('nan')):+.2f} | {g('LhR', 'RhR')} | {g('LaR', 'RaR')} | {g('Lkn', 'Rkn')} | {g('LhP', 'RhP')} |")
    if dem:
        L.append("")
        L.append("| run | phase | roll vs stand: robot / sim deg | LhR target-angle torque Nm robot / sim | RhR | LaR | RaR | LhR past cap % robot / sim | RhR past cap % |")
        L.append("|---|---|---|---|---|---|---|---|---|")
        for t, d in dem.items():
            a, b = d["robot_logged"], d.get("sim_rebuilt")
            if not b:
                continue
            for p in ("left", "right", "turnL", "turnR", "fwd", "combined"):
                if p not in a or p not in b:
                    continue
                kp_ = np.array(rob[t]["kp"]) if t in rob else np.array([200, 200, 200, 300, 40, 40] * 2 + [300.0])
                tq = lambda r, k, j: kp_[j] * (r[p][k]["u_mean"] - r[p][k]["q_mean"])
                L.append(f"| {t} | {p} (n {a[p]['n']}) | {a[p]['roll_mean'] - a['stand']['roll_mean']:+.2f} / {b[p]['roll_mean'] - b['stand']['roll_mean']:+.2f} | "
                         + " | ".join(f"{tq(a, k, j):+.1f} / {tq(b, k, j):+.1f}" for k, j in (("hip roll L", 2), ("hip roll R", 8), ("ankle roll L", 5), ("ankle roll R", 11)))
                         + f" | {100 * a[p]['hip roll L']['past_cap']:.1f} / {100 * b[p]['hip roll L']['past_cap']:.1f} | {100 * a[p]['hip roll R']['past_cap']:.1f} / {100 * b[p]['hip roll R']['past_cap']:.1f} |")
        L.append("")
        L.append("| run | phase / support | n robot / sim | LhR torque Nm robot / sim | RhR robot / sim |")
        L.append("|---|---|---|---|---|")
        for t, d in dem.items():
            if "support_sim" not in d:
                continue
            for key in sorted(d["support_robot"]):
                if key.split("/")[0] not in ("left", "right") or key not in d["support_sim"]:
                    continue
                a, b = d["support_robot"][key], d["support_sim"][key]
                L.append(f"| {t} | {key} | {a['n']} / {b['n']} | {a['LhR']:+.1f} / {b['LhR']:+.1f} | {a['RhR']:+.1f} / {b['RhR']:+.1f} |")
        L.append("")
        L.append("| run | d target / d roll (rad per deg of observed right-side-down roll): LhR, RhR, LaR, RaR |")
        L.append("|---|---|")
        for t, d in dem.items():
            v = d["sens_per_deg_roll"]
            L.append(f"| {t} | {v['LhR']:+.4f}, {v['RhR']:+.4f}, {v['LaR']:+.4f}, {v['RaR']:+.4f} |")
    inv = {t: json.load(open(f)) for t in RUNS for f in [os.path.join(OUT, f"invdyn_{t}.json")] if os.path.exists(f)}
    if inv:
        L.append("")
        L.append("| joint (swing) | runs | samples | s = tau_est / tau_model, median (range) | F Nm, median (range) | F 90% CI covers 0 in | b Nm s/rad, median (range) | R2 median |")
        L.append("|---|---|---|---|---|---|---|---|")
        for j in range(12):
            v = [o["joints"][SHORT[j]] for o in inv.values()]
            fmt = lambda k, f="{:.2f}": f"{f.format(np.median([x[k] for x in v]))} ({f.format(min(x[k] for x in v))}..{f.format(max(x[k] for x in v))})"
            cov = sum(1 for x in v if x["F_ci"][0] <= 0.0 <= x["F_ci"][1])
            L.append(f"| {NAMES[j]} | {len(v)} | {sum(x['n'] for x in v)} | {fmt('s')} | {fmt('F', '{:+.2f}')} | {cov} of {len(v)} | {fmt('b', '{:+.1f}')} | {np.median([x['r2'] for x in v]):.2f} |")
        summ["invdyn"] = {SHORT[j]: {k: float(np.median([o["joints"][SHORT[j]][k] for o in inv.values()])) for k in ("s", "F", "b", "c", "r2")} for j in range(12)}
        json.dump(summ, open(os.path.join(OUT, "summary.json"), "w"), indent=1)
    open(os.path.join(OUT, "summary_tables.md"), "w").write("\n".join(L) + "\n")
    print("\n".join(L))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["robot", "demand", "openloop", "invdyn", "report"])
    ap.add_argument("--tags", nargs="*", help=f"runs (default all): {' '.join(RUNS)}")
    ap.add_argument("--configs", nargs="*", help=f"openloop: actuator variants (default all): {' '.join(OL_CONFIGS)}")
    ap.add_argument("--every", type=float, default=1.0, help="openloop: a window every N s of the walk")
    args = ap.parse_args()
    {"robot": robot_cmd, "demand": demand_cmd, "openloop": openloop_cmd, "invdyn": invdyn_cmd, "report": report_cmd}[args.cmd](args)


if __name__ == "__main__":
    main()
