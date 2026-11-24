#!/usr/bin/env python3
"""torque_stats.py robot|sim|report -- how much joint torque the walk policies use on the H1-2, robot vs the closed-loop MuJoCo rig,
and what candidate "save torque" training terms would cost them (2026-11-25). Analysis only: reads the robot bags, the tab logs and
finished replay dirs; never starts a rig, Isaac or a training; writes only under logs/replay/torque_stats/.

Builds on tools/actuator_id.py (imported, not copied): the 8 walk runs (RUNS), load_run (one clock, walk window, command phases),
bridge_wire (the Bridge setter rebuilt at 1 kHz: slew, then the cap q +- 0.6 tau_lim / kp), feet_heights / support_of (stance /
swing by FK), q_rate (d/dt q) and Policy (the walk ONNX + its deploy.yaml contract, for the sim side).

Two torques per joint j, both against the training model's limit tau_lim (200 hips / torso, 300 knees, 60 ankle pitch, 40 ankle roll):
  reported  tau_est   the motor driver's current-based estimate (robot: the bag, ~483 Hz, resampled to 1 kHz). It already contains
                      the Bridge cap: the P term never exceeds 0.6 tau_lim, only the kd term can push |tau_est| past it.
  demanded  kp (u - q)   the P term BEFORE the cap: u = the slewed target the setter holds (robot, 1 kHz), q = the measured angle.
                      This is what the cap compares with 0.6 tau_lim, so  share(|kp (u - q)| > 0.6 tau_lim) = the cap-binding share.
  "Isaac"   min(max(kp (u - q) - kd dq, -tau_lim), tau_lim)  the torque the TRAINING actuator (IdealPD, no cap, clipped at tau_lim)
                      would apply for the same target and state: the training-side proxy for a term on applied torque.
Worked: hip roll kp 200, u - q = 0.75 rad -> demanded 150 Nm = 0.75 tau_lim; the cap sends 0.6 rad -> 120 Nm; Isaac would apply
150 Nm minus kd dq.

The sim side (closed-loop rig replays of the same runs) records no torque and no action: its demand is rebuilt at the 50 Hz policy
frames from state.bin (actuator_id.Policy.rollout: the same ONNX on the sim's own state) as kp (u_k - q_k) at the frame instant, and
the robot's demand is ALSO given on its 50 Hz frames (logged action, observed q) so the two sit side by side on one definition.
Two sim sets: "zero" = the rig as the exam runs it (4 ms wire delay; state.bin for uni / cover / enc02 / t28w only) and "d6" = the
same replay with a 6-frame (12 ms) wire delay, the robot's measured loop (state.bin for all 8 runs). The sim's exact cap binding
comes from its rig.log TAU CAP ticks (2 ms each); its mechanical power and sum tau^2 over the 27 body motors from record.json.

Subcommands
  robot   (tv env)        per run: reported / demanded / Isaac torque statistics per joint, per command phase, stance / swing,
                          episodes above 0.6 and 1.0 x tau_lim, a 10 s I^2t, mechanical power and work, the balance stand before
                          the switch, and the candidate terms' per-sample means per phase -> robot_<tag>.json
  sim     (isaacsim env)  per run and sim set: the frame demand (robot logged vs sim rebuilt), the sim cap ticks, the sim
                          energy per replay segment -> sim_<set>_<tag>.json
  report  (tv env)        figures fig1..fig4 + summary_tables.md + summary.json

  ~/miniconda3/envs/tv/bin/python tools/torque_stats.py robot
  ~/miniconda3/envs/isaacsim/bin/python tools/torque_stats.py sim
  ~/miniconda3/envs/tv/bin/python tools/torque_stats.py report
"""
import argparse
import json
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import actuator_id as ai  # noqa: E402
import bag_read as br  # noqa: E402

OUT = os.path.join(ai.ROOT, "logs", "replay", "torque_stats")
RUNS = ai.RUNS
NAMES, SHORT = ai.NAMES, ai.SHORT
LIM = ai.TAU_LIM                      # 13: the training model's effort limits, legs + torso
NJ = 13
DT = ai.ROBOT_TICK                    # 1 kHz grid on the robot
FRAME = 0.02                          # 50 Hz policy frames
FRACS = (0.6, 0.8, 1.0)
ALPHAS = (0.4, 0.5, 0.6, 0.7)
# the quiet balance stand before the switch (s since the switch): on the floor, the balance holding, before the arm park ramp
BAL_WIN = {"t28w": (-25.0, -12.0)}
BAL_DEFAULT = (-16.0, -6.0)
# Part 3 phase groups
STOP_S = 2.0                          # "stop" = the first 2 s of a zero command after a moving one (the robot still stepping out)
GROUPS = {"stand": ("quiet", "stop"), "quiet": ("quiet",), "stop": ("stop",), "fwd": ("fwd",), "back": ("back",), "side": ("left", "right"), "turn": ("turnL", "turnR"),
          "combined": ("combined",), "walk": ("fwd", "back", "left", "right", "turnL", "turnR", "combined"),
          "all": ("quiet", "stop", "fwd", "back", "left", "right", "turnL", "turnR", "combined")}
LEG_OF = [0] * 6 + [1] * 6 + [None]   # joint -> leg (0 L, 1 R), torso None
KNEES, LATERAL = (3, 9), (0, 2, 5, 6, 8, 11)      # knee_torque_cap; lateral_torque_standing: hip yaw, hip roll, ankle roll


def sim_dir(tag, kind):
    """the closed-loop replay dir of a run: 'zero' = the rig as is (only where it has a state.bin), 'd6' = 12 ms wire delay"""
    if kind == "zero":
        return RUNS[tag][2]
    return RUNS[tag][1].replace("fit_", "mot_").replace("_zero", "_d6")


# ── small statistics ──────────────────────────────────────────────────────────────────────────────────────────────────────────
def runs_of(mask):
    """lengths (samples) of the contiguous True runs of a 1-D bool array"""
    e = np.diff(np.concatenate([[0], mask.astype(np.int8), [0]]))
    return np.nonzero(e == -1)[0] - np.nonzero(e == 1)[0]


def movmax(x, n):
    """max over t of the mean of x over n consecutive samples (x 1-D); and the index of the window end"""
    if len(x) < n:
        return float(np.mean(x)), len(x) - 1
    c = np.concatenate([[0.0], np.cumsum(x)])
    m = (c[n:] - c[:-n]) / n
    k = int(np.argmax(m))
    return float(m[k]), k + n - 1


def pct(x, p):
    return float(np.percentile(x, p)) if len(x) else float("nan")


def tstats(x, lim, dt):
    """|x| statistics of one joint's torque series x (Nm) on a uniform grid of step dt"""
    a = np.abs(x)
    f = a / lim
    o = {"rms": float(np.sqrt(np.mean(x ** 2))), "mean_abs": float(a.mean()), "p95": pct(a, 95), "p99": pct(a, 99),
         "max": float(a.max()), "lim": float(lim)}
    for fr in FRACS:
        k = f"{fr:.1f}"
        r = runs_of(f > fr) * dt * 1e3
        o[f"share_{k}"] = float((f > fr).mean())
        o[f"ep_{k}"] = {"n": int(len(r)), "med_ms": float(np.median(r)) if len(r) else 0.0,
                        "p95_ms": pct(r, 95) if len(r) else 0.0, "max_ms": float(r.max()) if len(r) else 0.0}
    return o


# the training's exploration noise on the TARGET: a ~ N(mu, sigma^2) per action dim, target = a scale + offset -> a torque noise
# kp scale sigma on the P term. sigma = t58's final train std 0.47 (studies/s5_stillness.json), scale 0.25 (env.yaml action term).
# Worked: hip roll 200 x 0.25 x 0.47 = 23.5 Nm = 0.12 tau_lim; knee 300 x 0.1175 = 35 Nm; ankle pitch 40 x 0.1175 = 4.7 Nm.
TRAIN_SIGMA, ACT_SCALE = 0.47, 0.25


def _hinge2_gauss(mu, s, a):
    """E[(|X| - a)_+^2] for X ~ N(mu, s^2) (closed form, both tails; a >= 0)"""
    from scipy.special import ndtr
    out = np.zeros_like(mu)
    for m_ in (mu - a, -mu - a):                                          # upper tail of X, upper tail of -X
        d = m_ / s
        out += (m_ ** 2 + s ** 2) * ndtr(d) + m_ * s * np.exp(-0.5 * d * d) / np.sqrt(2 * np.pi)
    return out


def _hinge1_gauss(mu, s, a):
    """E[(|X| - a)_+] for X ~ N(mu, s^2)"""
    from scipy.special import ndtr
    out = np.zeros_like(mu)
    for m_ in (mu - a, -mu - a):
        d = m_ / s
        out += m_ * ndtr(d) + s * np.exp(-0.5 * d * d) / np.sqrt(2 * np.pi)
    return out


def terms_noise(x, lim, kp, P13, P27, cmdn, stand):
    """the same terms as terms_of, in EXPECTATION over the training's exploration noise on the target (an estimate: the reward samples
    the torque after 3 of 4 substeps, when the joint has partly followed the noisy target, so this is the upper end)"""
    s = kp * ACT_SCALE * TRAIN_SIGMA                                       # Nm, per joint
    f, sf = x / lim, s / lim
    T = {f"H{int(100 * a):02d}": np.sum(_hinge2_gauss(f, sf, a), axis=1) for a in ALPHAS}
    T["L2"] = np.sum(f ** 2 + sf ** 2, axis=1)
    T["knee_cap"] = np.sum(_hinge1_gauss(x[:, KNEES], s[list(KNEES)], 100.0), axis=1)
    T["lat_std"] = np.sum((x[:, LATERAL] ** 2 + s[list(LATERAL)] ** 2) / 1e4, axis=1) * stand
    T["P13"] = P13
    T["energy"] = P27 * (1.0 - 0.5 * np.clip(cmdn / 0.1, 0.0, 1.0))
    return T


# ── robot ─────────────────────────────────────────────────────────────────────────────────────────────────────────────────────
def terms_of(x, lim, P13, P27, cmdn, stand):
    """the candidate and the existing torque terms per sample (x: (n, 13) Nm). Hinge and L2 over the 13 leg + torso joints."""
    f = np.abs(x) / lim
    T = {f"H{int(100 * a):02d}": np.sum(np.clip(f - a, 0.0, None) ** 2, axis=1) for a in ALPHAS}
    T["L2"] = np.sum(f ** 2, axis=1)
    T["knee_cap"] = np.sum(np.clip(np.abs(x[:, KNEES]) - 100.0, 0.0, None), axis=1)          # joint_torque_over_limit, 100 Nm
    T["lat_std"] = np.sum((x[:, LATERAL] / 100.0) ** 2, axis=1) * stand                    # lateral_torque_l2_standing
    T["P13"] = P13
    T["energy"] = P27 * (1.0 - 0.5 * np.clip(cmdn / 0.1, 0.0, 1.0))                         # energy_cmd_gated, moving_scale 0.5
    return T


def robot_one(tag):
    bag = RUNS[tag][0]
    R = ai.load_run(bag)
    D = ai.deploy(R["walk"])
    kp, kd = np.array(D["stiffness"][:NJ], float), np.array(D["damping"][:NJ], float)
    # 1 kHz walk grid: the setter's held + slewed target (cur), the cap, the measured q
    tg, cur, wire, bind, qg = ai.bridge_wire(R, kp)
    dem = kp * (cur - qg)
    tau = np.stack([np.interp(tg, R["t"], R["tau"][:, j]) for j in range(27)], axis=1)
    dq_s = ai.q_rate(R["t"], R["q"])                                         # d/dt q at the ji samples (27)
    dq = np.stack([np.interp(tg, R["t"], dq_s[:, j]) for j in range(27)], axis=1)
    isaac = np.clip(dem - kd * dq[:, :NJ], -LIM, LIM)
    ph = ai.phase_at(R, tg)
    ci = np.clip(np.searchsorted(R["cmd_t"], tg, side="right") - 1, 0, len(R["cmd_t"]) - 1)
    cmd = R["cmd"][ci]
    cmdn = np.linalg.norm(cmd, axis=1)
    last_move = np.maximum.accumulate(np.where(cmdn > 0, tg, -np.inf))
    ph2 = np.where(ph == "stand", np.where(tg - last_move < STOP_S, "stop", "quiet"), ph)    # stand split into stop / quiet
    th, zf = ai.feet_heights(R)
    swing = np.stack([np.interp(tg, th, zf[:, f]) > 0.015 for f in range(2)], axis=1)
    P13 = np.sum(np.abs(tau[:, :NJ] * dq[:, :NJ]), axis=1)
    P27 = np.sum(np.abs(tau * dq), axis=1)
    Wp13 = np.sum(np.clip(tau[:, :NJ] * dq[:, :NJ], 0.0, None), axis=1)
    tq2_13 = np.sum(tau[:, :NJ] ** 2, axis=1)
    tq2_27 = np.sum(tau ** 2, axis=1)
    out = {"tag": tag, "bag": bag, "walk": R["walk"], "kp": kp.tolist(), "kd": kd.tolist(), "lim": LIM.tolist(),
           "t_a": R["t_a"], "t_b": R["t_b"], "walk_s": float(R["t_b"] - R["t_a"]),
           "phase_s": {p: float((ph == p).sum() * DT) for p in ai.PHASES}, "joints": []}
    out["phase_s"].update({p: float((ph2 == p).sum() * DT) for p in ("quiet", "stop")})
    n10 = int(round(10.0 / DT))
    for j in range(NJ):
        o = {"j": j, "name": NAMES[j], "rep": tstats(tau[:, j], LIM[j], DT), "dem": tstats(dem[:, j], LIM[j], DT),
             "isaac": tstats(isaac[:, j], LIM[j], DT), "bind_share": float(bind[:, j].mean())}
        for key, x in (("rep", tau[:, j]), ("dem", dem[:, j])):
            v, k = movmax((x / LIM[j]) ** 2, n10)
            o[key]["i2t10_walk"] = v
            o[key]["i2t10_walk_t"] = float(tg[k])
            v1, _ = movmax(np.abs(x), n10)
            o[key]["absmean10_max"] = v1
        o["phase"] = {}
        for p in ai.PHASES + ["quiet", "stop"]:
            m = (ph2 == p) if p in ("quiet", "stop") else (ph == p)
            if m.sum() * DT < 1.0:
                continue
            a, r_ = np.abs(dem[m, j]) / LIM[j], np.abs(tau[m, j]) / LIM[j]
            o["phase"][p] = {"s": float(m.sum() * DT), "dem_p99": pct(a, 99), "dem_max": float(a.max()), "dem_share_0.6": float((a > 0.6).mean()),
                             "dem_share_1.0": float((a > 1.0).mean()), "rep_rms": float(np.sqrt(np.mean(r_ ** 2))), "rep_p99": pct(r_, 99),
                             "rep_mean_abs_nm": float(np.abs(tau[m, j]).mean())}
        if LEG_OF[j] is not None:
            o["support"] = {}
            for s_, m in (("stance", ~swing[:, LEG_OF[j]]), ("swing", swing[:, LEG_OF[j]])):
                if m.sum() * DT < 1.0:
                    continue
                a, r_ = np.abs(dem[m, j]) / LIM[j], np.abs(tau[m, j]) / LIM[j]
                o["support"][s_] = {"share_time": float(m.mean()), "dem_p99": pct(a, 99), "dem_max": float(a.max()),
                                    "dem_share_0.6": float((a > 0.6).mean()), "share_of_bind": float(bind[m, j].sum() / max(1, bind[:, j].sum())),
                                    "rep_rms": float(np.sqrt(np.mean(r_ ** 2))), "rep_p99": pct(r_, 99)}
        out["joints"].append(o)
    # the reported torque over the WHOLE bag (balance stand + walk + tail): the 10 s I^2t and the longest stretch above 0.6 / 1.0
    tw = np.arange(R["t"][0], R["t"][-1], DT)
    tw_tau = np.stack([np.interp(tw, R["t"], R["tau"][:, j]) for j in range(NJ)], axis=1)
    out["whole_bag"] = {"t0": float(tw[0]), "t1": float(tw[-1]), "joints": []}
    for j in range(NJ):
        f = np.abs(tw_tau[:, j]) / LIM[j]
        v, k = movmax(f ** 2, n10)
        out["whole_bag"]["joints"].append({"i2t10": v, "i2t10_t": float(tw[k]), "max_frac": float(f.max()), "t_max": float(tw[int(np.argmax(f))]),
                                           "longest_0.6_ms": float(runs_of(f > 0.6).max(initial=0) * DT * 1e3),
                                           "longest_1.0_ms": float(runs_of(f > 1.0).max(initial=0) * DT * 1e3)})
    # power and work per phase; per commanded metre on the translation phases (the robot has no odometry: /dog_odom is all zero)
    out["power"] = {}
    for g, ps in GROUPS.items():
        m = np.isin(ph2, ps)
        if m.sum() * DT < 1.0:
            continue
        v = np.linalg.norm(cmd[m, :2], axis=1)
        dist = float(v.sum() * DT)
        out["power"][g] = {"s": float(m.sum() * DT), "P13_mean": float(P13[m].mean()), "P13_p95": pct(P13[m], 95),
                           "P27_mean": float(P27[m].mean()), "P27_p95": pct(P27[m], 95), "Wpos13_J": float(Wp13[m].sum() * DT),
                           "mech13_J": float(P13[m].sum() * DT), "tau2_13_mean": float(tq2_13[m].mean()), "tau2_27_mean": float(tq2_27[m].mean()),
                           "dist_cmd_m": dist}
    # per replay-plan segment (pairs with the sim's record.json segments): 27-motor energy + sum tau^2, as the rig's exam counts them
    out["segments"] = []
    for i, s in enumerate(R["plan"]["segments"]):
        a, b = max(s["t0"], R["t_a"]), min(s["t0"] + s["dur"], R["t_b"])
        m = (tg >= a) & (tg < b)
        ok = (b - a) >= 0.9 * s["dur"] and m.sum() > 0
        out["segments"].append({"i": i, "name": s["name"], "phase": ai.phase5(s["vx"], s["vy"], s["wz"]), "dur": s["dur"], "ok": bool(ok),
                                "mech27_J": float(P27[m].sum() * DT) if ok else None, "tau2_27": float(tq2_27[m].sum() * DT) if ok else None,
                                "mech13_J": float(P13[m].sum() * DT) if ok else None, "tau2_13": float(tq2_13[m].sum() * DT) if ok else None,
                                "dist_cmd_m": float(np.hypot(s["vx"], s["vy"]) * s["dur"])})
    # the candidate terms: per-sample means per phase group, on the reported, the demanded and the Isaac-equivalent torque
    stand = (cmdn <= 0.03).astype(float)
    TT = {src: terms_of(x, LIM, P13, P27, cmdn, stand) for src, x in (("rep", tau[:, :NJ]), ("dem", dem), ("isaac", isaac))}
    TT["isaac_n"] = terms_noise(isaac, LIM, kp, P13, P27, cmdn, stand)      # training-like: + the exploration noise
    TT["dem_n"] = terms_noise(dem, LIM, kp, P13, P27, cmdn, stand)
    out["terms"] = {}
    for g, ps in GROUPS.items():
        m = np.isin(ph2, ps)
        if m.sum() * DT < 1.0:
            continue
        out["terms"][g] = {src: {k: {"mean": float(v[m].mean()), "p99": pct(v[m], 99), "max1s": movmax(v[m], int(1.0 / DT))[0]}
                                 for k, v in T.items()} for src, T in TT.items()}
    # is power blind to the cap episodes? mean P13 and the joint's own |tau dq| while that joint's demand is past 0.6, vs all walking
    mw = np.isin(ph2, GROUPS["walk"])
    anyb = bind.any(axis=1)
    out["power_in_bind"] = {"P13_walk": float(P13[mw].mean()), "P13_any_bind": float(P13[anyb].mean()) if bind.any() else None,
                            "time_share_any_bind": float(anyb[mw].mean()), "energy_share_any_bind": float(P13[mw & anyb].sum() / P13[mw].sum()),
                            **{f"{SHORT[j]}_own_walk": float(np.abs(tau[mw, j] * dq[mw, j]).mean()) for j in (2, 8, 5, 11)},
                            **{f"{SHORT[j]}_own_bind": (float(np.abs(tau[bind[:, j], j] * dq[bind[:, j], j]).mean()) if bind[:, j].any() else None) for j in (2, 8, 5, 11)},
                            **{f"{SHORT[j]}_absdq_bind": (float(np.abs(dq[bind[:, j], j]).mean()) if bind[:, j].any() else None) for j in (2, 8, 5, 11)},
                            **{f"{SHORT[j]}_absdq_walk": float(np.abs(dq[mw, j]).mean()) for j in (2, 8, 5, 11)}}
    # the cost of ONE episode under the demand hinge: integral over the episode of (|dem| / lim - alpha)^2 dt (s), per joint
    out["ep_cost"] = {}
    for a in (0.5, 0.6, 0.7):
        out["ep_cost"][f"H{int(100 * a)}"] = {}
        for j in range(NJ):
            x = np.clip(np.abs(dem[:, j]) / LIM[j] - a, 0.0, None) ** 2
            e = np.diff(np.concatenate([[0], (x > 0).astype(np.int8), [0]]))
            st, en = np.nonzero(e == 1)[0], np.nonzero(e == -1)[0]
            if len(st):
                c = np.array([x[i:k].sum() * DT for i, k in zip(st, en)])
                out["ep_cost"][f"H{int(100 * a)}"][SHORT[j]] = {"n": int(len(c)), "med_s": float(np.median(c)), "p95_s": pct(c, 95), "max_s": float(c.max()), "sum_s": float(c.sum())}
    # the hinge's per-joint split (which joints pay), walking, on the Isaac-equivalent torque
    m = np.isin(ph2, GROUPS["walk"])
    f = np.abs(isaac[m]) / LIM
    out["hinge_by_joint_walk"] = {f"H{int(100 * a):02d}": {SHORT[j]: float(np.mean(np.clip(f[:, j] - a, 0, None) ** 2)) for j in range(NJ)} for a in ALPHAS}
    # the balance stand before the switch (reported torque; quasi-static, so reported = demanded within the kd term)
    w0, w1 = BAL_WIN.get(tag, BAL_DEFAULT)
    mb = (R["t"] >= w0) & (R["t"] < w1)
    tb = R["tau"][mb].astype(float)
    dqb = dq_s[mb]
    out["balance"] = {"win": [w0, w1], "n": int(mb.sum()),
                      "joints": [{"mean_abs": float(np.abs(tb[:, j]).mean()), "rms": float(np.sqrt(np.mean(tb[:, j] ** 2))), "max": float(np.abs(tb[:, j]).max()),
                                  "mean_signed": float(tb[:, j].mean())} for j in range(NJ)],
                      "tau2_13_mean": float(np.mean(np.sum(tb[:, :NJ] ** 2, axis=1))), "tau2_27_mean": float(np.mean(np.sum(tb ** 2, axis=1))),
                      "P13_mean": float(np.mean(np.sum(np.abs(tb[:, :NJ] * dqb[:, :NJ]), axis=1))), "P27_mean": float(np.mean(np.sum(np.abs(tb * dqb), axis=1))),
                      "L2_13": float(np.mean(np.sum((tb[:, :NJ] / LIM) ** 2, axis=1))),
                      "lat_std": float(np.mean(np.sum((tb[:, LATERAL] / 100.0) ** 2, axis=1))),
                      "knee_cap": float(np.mean(np.sum(np.clip(np.abs(tb[:, KNEES]) - 100.0, 0, None), axis=1)))}
    # a short trace for the figure: hip rolls + knees, demanded and reported, around the largest demanded hip-roll episode
    jj = (2, 8)
    k = int(np.argmax(np.max(np.abs(dem[:, jj]) / LIM[list(jj)], axis=1)))
    m = (tg > tg[k] - 1.5) & (tg < tg[k] + 1.5)
    out["trace"] = {"t": tg[m][::4].tolist(), **{f"dem_{SHORT[j]}": dem[m, j][::4].tolist() for j in jj},
                    **{f"rep_{SHORT[j]}": tau[m, j][::4].tolist() for j in jj}, "phase": str(ph[k])}
    # the 10 s moving mean of (tau / lim)^2 over the walk, every 0.1 s, for the I^2t figure
    sub = int(round(0.1 / DT))
    out["i2t_series"] = {"t": tg[n10 - 1::sub].tolist()}
    for key, x in (("rep", tau[:, :NJ]), ("dem", dem)):
        for j in jj + (3, 9):
            c = np.concatenate([[0.0], np.cumsum((x[:, j] / LIM[j]) ** 2)])
            out["i2t_series"][f"{key}_{SHORT[j]}"] = ((c[n10:] - c[:-n10]) / n10)[::sub].tolist()
    json.dump(out, open(os.path.join(OUT, f"robot_{tag}.json"), "w"))
    jr = out["joints"]
    print(f"[{tag}] walk {out['walk_s']:.0f} s | dem p99/max (x lim) LhR {jr[2]['dem']['p99'] / LIM[2]:.2f}/{jr[2]['dem']['max'] / LIM[2]:.2f}"
          f" RhR {jr[8]['dem']['p99'] / LIM[8]:.2f}/{jr[8]['dem']['max'] / LIM[8]:.2f} Lkn {jr[3]['dem']['p99'] / LIM[3]:.2f}/{jr[3]['dem']['max'] / LIM[3]:.2f}"
          f" | P13 walk {out['power'].get('walk', {}).get('P13_mean', float('nan')):.0f} W stand {out['power'].get('stand', {}).get('P13_mean', float('nan')):.0f} W", flush=True)


def robot_cmd(args):
    os.makedirs(OUT, exist_ok=True)
    for tag in args.tags or list(RUNS):
        robot_one(tag)


# ── sim (+ the robot on its 50 Hz frames, one definition for both) ────────────────────────────────────────────────────────────
TICK_RE = re.compile(r"TAU CAP binding: joints \[([^\]]*)\] \(ticks \[([^\]]*)\]/s, worst excess (\d+)Nm")


def sim_cap(logfile, walk, t_a, t_b):
    """the rig's TAU CAP lines over the walk window: per-joint tick totals (2 ms each) and the worst excess over the cap (Nm) per joint
    on single-joint lines (the line's 'worst excess' is not attributed when several joints bind in the same second).
    The walk name must be the rig's (record.json 'walk', e.g. s5_stillness_t58), not the robot's policy dir name (s5_t58)."""
    tot, worst = np.zeros(NJ, int), np.zeros(NJ)
    t0, t_now = None, None
    for line in open(logfile, errors="replace"):
        a = ai.ACTIVE_RE.search(line)
        if a and a.group(1) == walk:
            t0 = float(a.group(2))
        m = ai.SIMT_RE.search(line)
        if m:
            t_now = float(m.group(1))
        c = TICK_RE.search(line)
        if c and t0 is not None and t_now is not None and t_a <= t_now - t0 <= t_b:
            js = [int(x) for x in c.group(1).split(",")]
            for jx, n in zip(js, c.group(2).split(",")):
                if jx < NJ:
                    tot[jx] += int(n)
            if len(js) == 1 and js[0] < NJ:
                worst[js[0]] = max(worst[js[0]], float(c.group(3)))
    return tot, worst, t0 is not None


def frame_stats(t, U, Q, ph, sup, kp):
    """the frame demand kp (u - q) per joint at the 50 Hz policy frames: percentiles, shares, longest run, per phase and support"""
    dem = kp * (U[:, :NJ] - Q[:, :NJ])
    last_move = np.maximum.accumulate(np.where(ph != "stand", t, -np.inf))
    ph2 = np.where(ph == "stand", np.where(t - last_move < STOP_S, "stop", "quiet"), ph)
    out = {"n": int(len(t)), "joints": []}
    for j in range(NJ):
        a = np.abs(dem[:, j]) / LIM[j]
        o = {"p95": pct(a, 95), "p99": pct(a, 99), "max": float(a.max()), "rms_nm": float(np.sqrt(np.mean(dem[:, j] ** 2)))}
        for fr in FRACS:
            o[f"share_{fr:.1f}"] = float((a > fr).mean())
            o[f"longest_{fr:.1f}_ms"] = float(runs_of(a > fr).max(initial=0) * FRAME * 1e3)
        o["i2t10"] = movmax(a ** 2, int(round(10.0 / FRAME)))[0]
        o["phase"] = {}
        for p in ai.PHASES + ["quiet", "stop"]:
            m = (ph2 == p) if p in ("quiet", "stop") else (ph == p)
            if m.sum() >= 25:
                o["phase"][p] = {"n": int(m.sum()), "p99": pct(a[m], 99), "max": float(a[m].max()), "share_0.6": float((a[m] > 0.6).mean()),
                                 "mean_nm": float(np.abs(dem[m, j]).mean())}
        if LEG_OF[j] is not None:
            swing = sup == ("R" if LEG_OF[j] == 0 else "L")              # the other leg in single support = this leg swings
            o["support"] = {s_: {"n": int(m.sum()), "p99": pct(a[m], 99), "share_0.6": float((a[m] > 0.6).mean())}
                            for s_, m in (("stance", ~swing), ("swing", swing)) if m.sum() >= 25}
        out["joints"].append(o)
    f = np.abs(dem) / LIM
    out["terms"] = {}
    for g, ps in GROUPS.items():
        m = np.isin(ph2, ps)
        if m.sum() < 25:
            continue
        out["terms"][g] = {**{f"H{int(100 * a_):02d}": float(np.mean(np.sum(np.clip(f[m] - a_, 0, None) ** 2, axis=1))) for a_ in ALPHAS},
                           "L2": float(np.mean(np.sum(f[m] ** 2, axis=1))), "n": int(m.sum())}
    return out


def sim_cmd(args):
    import replay_align as ra
    os.makedirs(OUT, exist_ok=True)
    for tag in args.tags or list(RUNS):
        bag = RUNS[tag][0]
        R = ai.load_run(bag)
        pol = ai.Policy(R["walk"])
        Dp = ai.deploy(R["walk"])
        kp = np.array(Dp["stiffness"][:27], float)
        # the action clip of deploy.yaml / training (knees [0.45, 2.5] rad) acts on the target the PD sees, not on last_action
        clip = np.array(Dp["actions"]["JointPositionAction"]["clip"], float)
        target = lambda a: np.clip(a * pol.scale + pol.offset, clip[:, 0], clip[:, 1])
        # the robot on its own 50 Hz frames: the logged action -> target, the observed q (as actuator_id demand)
        t = R["pio_t"]
        ok = (t > R["t_a"]) & (t < R["t_b"])
        q_rob = np.zeros((len(t), 27))
        q_rob[:, pol.obs_sdk] = R["obs"][:, 6:33] + pol.default
        U_log = np.zeros((len(t), 27))
        U_log[:, pol.act_sdk] = target(R["act"])
        raw_kn = (R["act"] * pol.scale + pol.offset)[:, [list(pol.act_sdk).index(3), list(pol.act_sdk).index(9)]]
        knee_floor = [float((raw_kn[ok, i] < 0.45).mean()) for i in range(2)]
        ci = np.clip(np.searchsorted(R["cmd_t"], t, side="right") - 1, 0, len(R["cmd_t"]) - 1)
        ph_r = np.array([ai.phase5(*c) for c in R["cmd"][ci]])
        qi = R["quat"] * np.sign(np.sum(R["quat"] * R["quat"][0], axis=1))[:, None]
        k = np.clip(np.searchsorted(R["t"], t) - 1, 0, len(R["t"]) - 1)
        sup_r = ai.support_of(ai.qmul(qi[k[ok]], ai.qz(-q_rob[ok, 12])), q_rob[ok])
        robot_frames = frame_stats(t[ok], U_log[ok], q_rob[ok], ph_r[ok], sup_r, kp[:NJ])
        for kind in ("zero", "d6"):
            # the cap ticks + energy come from the replay of this set that the exam-style tables use (zero: fit_*_zero, all 8 runs);
            # the frame demand needs a state.bin (zero: vid_* / fit_1124_cover_zero for 4 runs; d6: every run)
            capdir = RUNS[tag][1] if kind == "zero" else sim_dir(tag, "d6")
            d = sim_dir(tag, kind)
            if not os.path.exists(os.path.join(ai.REPLAY, capdir, "rig.log")):
                continue
            rec = json.load(open(os.path.join(ai.REPLAY, capdir, "record.json")))
            ticks, worst, found = sim_cap(os.path.join(ai.REPLAY, capdir, "rig.log"), rec["walk"], R["t_a"], R["t_b"])
            out = {"tag": tag, "kind": kind, "dir": d, "capdir": capdir, "walk": rec["walk"], "t_a": R["t_a"], "t_b": R["t_b"],
                   "walk_s": float(R["t_b"] - R["t_a"]), "sim": None, "robot_frames": robot_frames, "knee_floor_share_robot": knee_floor,
                   "cap_ticks": ticks.tolist(), "cap_found_walk": found, "cap_share": (ticks * ai.SIM_TICK / (R["t_b"] - R["t_a"])).tolist(),
                   "cap_worst_excess_nm": worst.tolist(),
                   "segments": [{"name": s_["name"], "dur": s_["dur"], **(s_.get("energy") or {})} for s_ in rec["segments"]]}
            if d and os.path.exists(os.path.join(ai.REPLAY, d, "state.bin")):
                rep = ra.load_replay(os.path.join(ai.REPLAY, d))
                ts, Qs, info = ra.load_state(rep)
                m = (ts > -0.5) & (ts < R["t_b"] + 0.5)
                ts, Qs = ts[m], Qs[m]
                qs = Qs[:, 7:34]
                quat_t = ai.qmul(Qs[:, 3:7], ai.qz(qs[:, 12]))
                cmd_s = ai.plan_cmd(R["plan"], ts)
                U_s = np.zeros((len(ts), 27))
                A_s = pol.rollout(ts, quat_t, qs, cmd_s)
                U_s[:, pol.act_sdk] = target(A_s)
                raw_s = (A_s * pol.scale + pol.offset)[:, [list(pol.act_sdk).index(3), list(pol.act_sdk).index(9)]]
                ph_s = np.array([ai.phase5(*c) for c in cmd_s])
                oks = (ts > R["t_a"]) & (ts < R["t_b"])
                sup_s = ai.support_of(Qs[oks, 3:7], qs[oks])
                out.update({"clock": info, "sim": frame_stats(ts[oks], U_s[oks], qs[oks], ph_s[oks], sup_s, kp[:NJ]),
                            "knee_floor_share_sim": [float((raw_s[oks, i] < 0.45).mean()) for i in range(2)]})
            json.dump(out, open(os.path.join(OUT, f"sim_{kind}_{tag}.json"), "w"))
            rj = robot_frames["joints"]
            sj = out["sim"]["joints"] if out["sim"] else None
            print(f"[{tag} {kind}] walk name {rec['walk']} found {found} | frame p99 robot/sim LhR {rj[2]['p99']:.2f}/{sj[2]['p99'] if sj else float('nan'):.2f}"
                  f" RhR {rj[8]['p99']:.2f}/{sj[8]['p99'] if sj else float('nan'):.2f} Lkn {rj[3]['p99']:.2f}/{sj[3]['p99'] if sj else float('nan'):.2f}"
                  f" | sim cap ticks {ticks.tolist()} | knee floor robot {knee_floor}", flush=True)


# ── report ────────────────────────────────────────────────────────────────────────────────────────────────────────────────────
C_ROB, C_SIM, C_D6, INK, INK2, SURF = "#2a78d6", "#eb6834", "#1baf7a", "#0b0b0b", "#52514e", "#fcfcfb"   # dataviz slots 1-3


def report_cmd(args):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    rob = {t: json.load(open(f)) for t in RUNS for f in [os.path.join(OUT, f"robot_{t}.json")] if os.path.exists(f)}
    simall = {(k, t): json.load(open(f)) for k in ("zero", "d6") for t in RUNS for f in [os.path.join(OUT, f"sim_{k}_{t}.json")] if os.path.exists(f)}
    sim = {k: v for k, v in simall.items() if v["sim"]}                  # with a state.bin: the frame demand
    L = []
    med = lambda v: float(np.median(v)) if len(v) else float("nan")
    tags = [t for t in RUNS if t in rob]
    J12 = list(range(NJ))

    # table A: per joint, pooled over the runs (median over runs, max over runs for the max): reported and demanded (robot 1 kHz)
    L.append("## A. Robot, 1 kHz, walk window: reported tau_est and demanded kp (u - q), as a fraction of tau_lim (median over 8 runs; max = max over runs)")
    L.append("| joint | lim Nm | rep rms | rep mean abs Nm | rep p95 | rep p99 | rep max | dem p95 | dem p99 | dem max | dem > 0.6 % | dem > 0.8 % | dem > 1.0 % | ep > 0.6 n (sum) | ep median ms | ep p95 ms | ep LONGEST ms | dem > 1.0 longest ms | rep > 0.6 longest ms |")
    L.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for j in J12:
        r = [rob[t]["joints"][j] for t in tags]
        lim = LIM[j]
        g = lambda s, k: med([x[s][k] for x in r]) / lim
        L.append(f"| {NAMES[j]} | {lim:.0f} | {g('rep', 'rms'):.2f} | {med([x['rep']['mean_abs'] for x in r]):.1f} | {g('rep', 'p95'):.2f} | {g('rep', 'p99'):.2f} | "
                 f"{max(x['rep']['max'] for x in r) / lim:.2f} | {g('dem', 'p95'):.2f} | {g('dem', 'p99'):.2f} | {max(x['dem']['max'] for x in r) / lim:.2f} | "
                 f"{100 * med([x['dem']['share_0.6'] for x in r]):.2f} | {100 * med([x['dem']['share_0.8'] for x in r]):.3f} | {100 * med([x['dem']['share_1.0'] for x in r]):.3f} | "
                 f"{sum(x['dem']['ep_0.6']['n'] for x in r)} | {med([x['dem']['ep_0.6']['med_ms'] for x in r if x['dem']['ep_0.6']['n']]):.0f} | "
                 f"{med([x['dem']['ep_0.6']['p95_ms'] for x in r if x['dem']['ep_0.6']['n']]):.0f} | {max(x['dem']['ep_0.6']['max_ms'] for x in r):.0f} | "
                 f"{max(x['dem']['ep_1.0']['max_ms'] for x in r):.0f} | {max(x['rep']['ep_0.6']['max_ms'] for x in r):.0f} |")
    L.append("")
    # table A2: per run, the four headline joints (p99 / max demanded, share > 0.6)
    L.append("## A2. Per run: demanded p99 / max (x tau_lim) and % of walking time above 0.6, robot 1 kHz")
    hj = (2, 8, 3, 9, 4, 10, 5, 11)
    L.append("| run | walk s | " + " | ".join(SHORT[j] for j in hj) + " |")
    L.append("|---|---|" + "---|" * len(hj))
    for t in tags:
        r = rob[t]["joints"]
        L.append(f"| {t} | {rob[t]['walk_s']:.0f} | " + " | ".join(f"{r[j]['dem']['p99'] / LIM[j]:.2f} / {r[j]['dem']['max'] / LIM[j]:.2f}, {100 * r[j]['dem']['share_0.6']:.2f}%" for j in hj) + " |")
    L.append("")

    # table B: robot vs sim on the 50 Hz frames (one definition), per joint, pooled
    for kind in ("zero", "d6"):
        ts_ = [t for t in tags if (kind, t) in sim]
        if not ts_:
            continue
        L.append(f"## B-{kind}. Frame demand kp (u_k - q_k) at the 50 Hz policy frames, robot logged vs sim '{kind}' rebuilt, runs {' '.join(ts_)} (median over runs; max over runs)")
        L.append("| joint | p99 robot / sim | max robot / sim | > 0.6 % frames robot / sim | longest > 0.6 ms robot / sim | sim cap binding % of time (rig.log, 2 ms ticks) | robot cap binding % (1 kHz) |")
        L.append("|---|---|---|---|---|---|---|")
        for j in J12:
            a = [sim[(kind, t)]["robot_frames"]["joints"][j] for t in ts_]
            b = [sim[(kind, t)]["sim"]["joints"][j] for t in ts_]
            cs = [sim[(kind, t)]["cap_share"][j] for t in ts_]
            rb = [rob[t]["joints"][j]["bind_share"] for t in ts_]
            L.append(f"| {NAMES[j]} | {med([x['p99'] for x in a]):.2f} / {med([x['p99'] for x in b]):.2f} | {max(x['max'] for x in a):.2f} / {max(x['max'] for x in b):.2f} | "
                     f"{100 * med([x['share_0.6'] for x in a]):.2f} / {100 * med([x['share_0.6'] for x in b]):.2f} | "
                     f"{max(x['longest_0.6_ms'] for x in a):.0f} / {max(x['longest_0.6_ms'] for x in b):.0f} | {100 * med(cs):.3f} | {100 * med(rb):.3f} |")
        L.append("")
        L.append("")

    # table B0: time above 0.6 x tau_lim = the cap binding, every run: robot (1 kHz rebuild) vs the rig's own TAU CAP ticks (2 ms)
    jj = (2, 8, 5, 11, 4, 10, 3, 9)
    L.append("## B0. Seconds of walking with the demand above 0.6 x tau_lim (= the cap binding): robot 1 kHz rebuild / sim zero rig.log / sim d6 rig.log")
    L.append("| run | walk s | sim walk name (found in rig.log) | " + " | ".join(SHORT[j] for j in jj) + " | sim zero worst excess over cap Nm LhR / RhR |")
    L.append("|---|---|---|" + "---|" * len(jj) + "---|")
    tot = np.zeros((3, NJ))
    for t in tags:
        z, d6 = simall.get(("zero", t)), simall.get(("d6", t))
        w = rob[t]["walk_s"]
        rb = np.array([rob[t]["joints"][j]["bind_share"] for j in J12]) * w
        zs = np.array(z["cap_share"]) * w if z else np.full(NJ, np.nan)
        ds = np.array(d6["cap_share"]) * w if d6 else np.full(NJ, np.nan)
        tot += np.nan_to_num(np.stack([rb, zs, ds]))
        L.append(f"| {t} | {w:.0f} | {z['walk'] if z else '-'} ({z['cap_found_walk'] if z else '-'}) | " + " | ".join(f"{rb[j]:.2f} / {zs[j]:.2f} / {ds[j]:.2f}" for j in jj)
                 + (f" | {z['cap_worst_excess_nm'][2]:.0f} / {z['cap_worst_excess_nm'][8]:.0f} |" if z else " | - |"))
    W = sum(rob[t]["walk_s"] for t in tags)
    L.append(f"| total | {W:.0f} | | " + " | ".join(f"{tot[0, j]:.2f} / {tot[1, j]:.2f} / {tot[2, j]:.2f}" for j in jj) + " | |")
    L.append(f"| % of walk | | | " + " | ".join(f"{100 * tot[0, j] / W:.2f} / {100 * tot[1, j] / W:.2f} / {100 * tot[2, j] / W:.2f}" for j in jj) + " | |")
    L.append("")

    # table C: by phase (robot 1 kHz, pooled) for the headline joints
    L.append("## C. By command phase, robot 1 kHz: demanded p99 (x lim) / % time > 0.6, median over the runs that have >= 1 s of the phase")
    hj = (2, 8, 3, 9, 4, 10, 5, 11)
    L.append("| phase | runs | s (sum) | " + " | ".join(SHORT[j] for j in hj) + " | reported rms LhR / RhR (x lim) |")
    L.append("|---|---|---|" + "---|" * len(hj) + "---|")
    for p in ai.PHASES + ["quiet", "stop"]:
        rr_ = [t for t in tags if p in rob[t]["joints"][2]["phase"]]
        if not rr_:
            continue
        cell = lambda j: f"{med([rob[t]['joints'][j]['phase'][p]['dem_p99'] for t in rr_]):.2f} / {100 * med([rob[t]['joints'][j]['phase'][p]['dem_share_0.6'] for t in rr_]):.2f}%"
        L.append(f"| {p} | {len(rr_)} | {sum(rob[t]['joints'][2]['phase'][p]['s'] for t in rr_):.0f} | " + " | ".join(cell(j) for j in hj)
                 + f" | {med([rob[t]['joints'][2]['phase'][p]['rep_rms'] for t in rr_]):.2f} / {med([rob[t]['joints'][8]['phase'][p]['rep_rms'] for t in rr_]):.2f} |")
    L.append("")
    # the same by phase for the sim (frames) vs robot (frames), d6 set (all 8 runs)
    for kind in ("d6", "zero"):
        ts_ = [t for t in tags if (kind, t) in sim]
        if not ts_:
            continue
        L.append(f"## C-{kind}. By phase on the 50 Hz frames, robot / sim '{kind}': demanded p99 (x lim), median over runs")
        L.append("| phase | " + " | ".join(SHORT[j] for j in hj) + " |")
        L.append("|---|" + "---|" * len(hj))
        for p in ai.PHASES + ["quiet", "stop"]:
            rr_ = [t for t in ts_ if p in sim[(kind, t)]["sim"]["joints"][2]["phase"] and p in sim[(kind, t)]["robot_frames"]["joints"][2]["phase"]]
            if not rr_:
                continue
            cell = lambda j: f"{med([sim[(kind, t)]['robot_frames']['joints'][j]['phase'][p]['p99'] for t in rr_]):.2f} / {med([sim[(kind, t)]['sim']['joints'][j]['phase'][p]['p99'] for t in rr_]):.2f}"
            L.append(f"| {p} | " + " | ".join(cell(j) for j in hj) + " |")
        L.append("")

    # table D: stance vs swing (robot 1 kHz)
    L.append("## D. Stance vs swing, robot 1 kHz (swing = that sole > 1.5 cm above the other): demanded p99 (x lim), % > 0.6, share of the cap-binding time in this state; median over runs")
    L.append("| joint | stance share of time | stance p99 | stance > 0.6 % | swing p99 | swing > 0.6 % | binding in stance % |")
    L.append("|---|---|---|---|---|---|---|")
    for j in range(12):
        r = [rob[t]["joints"][j]["support"] for t in tags if "stance" in rob[t]["joints"][j]["support"] and "swing" in rob[t]["joints"][j]["support"]]
        L.append(f"| {NAMES[j]} | {med([x['stance']['share_time'] for x in r]):.2f} | {med([x['stance']['dem_p99'] for x in r]):.2f} | {100 * med([x['stance']['dem_share_0.6'] for x in r]):.2f} | "
                 f"{med([x['swing']['dem_p99'] for x in r]):.2f} | {100 * med([x['swing']['dem_share_0.6'] for x in r]):.2f} | {100 * med([x['stance']['share_of_bind'] for x in r if x['stance']['share_of_bind'] > 0] or [float('nan')]):.0f} |")
    L.append("")

    # table E: longest episodes + I^2t (the overload question)
    L.append("## E. Longest continuous stretch above 0.6 / 1.0 x tau_lim and the 10 s I^2t = max_t mean_{10 s} (tau / tau_lim)^2, per joint, max over the 8 runs")
    L.append("| joint | dem > 0.6 longest ms (run) | dem > 1.0 longest ms | rep > 0.6 longest ms, whole bag | rep > 1.0 longest ms, whole bag | I2t10 dem, walk (run) | I2t10 rep, whole bag (run) | max 10 s mean abs rep Nm |")
    L.append("|---|---|---|---|---|---|---|---|")
    for j in J12:
        r = {t: rob[t]["joints"][j] for t in tags}
        wb = {t: rob[t]["whole_bag"]["joints"][j] for t in tags}
        a = max(r, key=lambda t: r[t]["dem"]["ep_0.6"]["max_ms"])
        b = max(r, key=lambda t: r[t]["dem"]["i2t10_walk"])
        c = max(wb, key=lambda t: wb[t]["i2t10"])
        L.append(f"| {NAMES[j]} | {r[a]['dem']['ep_0.6']['max_ms']:.0f} ({a}) | {max(r[t]['dem']['ep_1.0']['max_ms'] for t in tags):.0f} | "
                 f"{max(wb[t]['longest_0.6_ms'] for t in tags):.0f} | {max(wb[t]['longest_1.0_ms'] for t in tags):.0f} | "
                 f"{r[b]['dem']['i2t10_walk']:.4f} ({b}) | {wb[c]['i2t10']:.4f} ({c}) | {max(r[t]['rep']['absmean10_max'] for t in tags):.1f} |")
    L.append("")

    # table F: balance stand (robot per joint) + 27-motor totals robot vs sim
    L.append("## F. The balance stand before the switch (robot, reported): mean |tau| Nm per joint; and the walk policy's own stand phase (robot 1 kHz reported mean |tau| / sim frame demand mean |kp (u - q)|)")
    L.append("| run | window s | " + " | ".join(SHORT[j] for j in J12) + " | sum tau^2, 13 | sum tau^2, 27 |")
    L.append("|---|---|" + "---|" * NJ + "---|---|")
    for t in tags:
        b = rob[t]["balance"]
        L.append(f"| {t} | {b['win'][0]:.0f}..{b['win'][1]:.0f} | " + " | ".join(f"{b['joints'][j]['mean_abs']:.0f}" for j in J12) + f" | {b['tau2_13_mean']:.0f} | {b['tau2_27_mean']:.0f} |")
    L.append(f"| median | | " + " | ".join(f"{med([rob[t]['balance']['joints'][j]['mean_abs'] for t in tags]):.0f}" for j in J12)
             + f" | {med([rob[t]['balance']['tau2_13_mean'] for t in tags]):.0f} | {med([rob[t]['balance']['tau2_27_mean'] for t in tags]):.0f} |")
    L.append("")
    L.append("Walk policy, QUIET stand (cmd = 0, more than 2 s after the last moving command), mean |tau| Nm: robot reported (1 kHz) / sim d6 frame demand mean |kp (u - q)| (quasi-static, so demand = torque within the kd term):")
    L.append("")
    L.append("| run | " + " | ".join(SHORT[j] for j in J12) + " |")
    L.append("|---|" + "---|" * NJ)
    for t in tags:
        if ("d6", t) not in sim or "quiet" not in rob[t]["joints"][0]["phase"]:
            continue
        sj = sim[("d6", t)]["sim"]["joints"]
        L.append(f"| {t} | " + " | ".join(f"{rob[t]['joints'][j]['phase']['quiet']['rep_mean_abs_nm']:.0f} / {sj[j]['phase']['quiet']['mean_nm']:.0f}" if 'quiet' in sj[j]['phase'] else "-" for j in J12) + " |")
    L.append("")

    # table G: power + energy per phase, robot vs sim (27 motors, the rig's own accounting)
    L.append("## G. Mechanical power sum_j |tau_j dq_j| and sum tau^2: robot (reported tau, d/dt q) vs the sim's record.json (27 body motors), per phase, median over runs")
    L.append("| phase | robot P13 mean W | robot P13 p95 W | robot P27 mean W | sim zero P27 W | sim d6 P27 W | robot sum tau^2 27 | sim zero sum tau^2 27 | sim d6 sum tau^2 27 | robot mech13 J per cmd m | robot W+ 13 J per cmd m |")
    L.append("|---|---|---|---|---|---|---|---|---|---|---|")
    for g in ("stand", "quiet", "stop", "fwd", "back", "side", "turn", "combined", "walk"):
        rr_ = [t for t in tags if g in rob[t]["power"]]
        if not rr_:
            continue
        P = lambda k: med([rob[t]["power"][g][k] for t in rr_])

        def simP(kind, key):
            vals = []
            for t in rr_:
                if (kind, t) not in simall:
                    continue
                segs = simall[(kind, t)]["segments"][1:]                       # [0] = bal_settle
                rs = rob[t]["segments"]
                E = T_ = 0.0
                for s_, r_ in zip(segs, rs):
                    if r_["ok"] and r_["phase"] in GROUPS[g] + (("stand",) if g == "stand" else ()) and s_.get("mech_J") is not None:
                        E += s_["mech_J"] if key == "P" else s_["tau2"]
                        T_ += s_["dur"]
                if T_ > 0:
                    vals.append(E / T_)
            return med(vals)

        def robP(key):
            vals = []
            for t in rr_:
                E = T_ = 0.0
                for r_ in rob[t]["segments"]:
                    if r_["ok"] and r_["phase"] in GROUPS[g] + (("stand",) if g == "stand" else ()):
                        E += r_["mech27_J"] if key == "P" else r_["tau2_27"]
                        T_ += r_["dur"]
                if T_ > 0:
                    vals.append(E / T_)
            return med(vals)
        dm = [rob[t]["power"][g]["dist_cmd_m"] for t in rr_]
        per_m = lambda k: med([rob[t]["power"][g][k] / rob[t]["power"][g]["dist_cmd_m"] for t in rr_ if rob[t]["power"][g]["dist_cmd_m"] > 1.0]) if max(dm) > 1.0 else float("nan")
        L.append(f"| {g} | {P('P13_mean'):.0f} | {P('P13_p95'):.0f} | {robP('P'):.0f} | {simP('zero', 'P'):.0f} | {simP('d6', 'P'):.0f} | {robP('T'):.0f} | {simP('zero', 'T'):.0f} | {simP('d6', 'T'):.0f} | {per_m('mech13_J'):.0f} | {per_m('Wpos13_J'):.0f} |")
    L.append("")

    # table H: candidate terms per phase for t58 + median over runs (per-sample means, i.e. the logged income per second at weight 1)
    L.append("## H. Candidate terms: mean per sample (= the Episode_Reward income per second at weight 1), t58 and the median over runs; source rep = reported (capped) torque, isaac = the Isaac-equivalent uncapped PD, dem = the P term before the cap")
    keys = ["H40", "H50", "H60", "H70", "L2", "P13", "energy", "knee_cap", "lat_std"]
    L.append("| run | phase | src | " + " | ".join(keys) + " |")
    L.append("|---|---|---|" + "---|" * len(keys))
    for who in ("t58", "median"):
        for g in ("quiet", "stop", "fwd", "side", "turn", "walk", "all"):
            for src in ("rep", "isaac", "dem", "isaac_n", "dem_n"):
                if who == "t58":
                    if "t58" not in rob or g not in rob["t58"]["terms"]:
                        continue
                    vals = [rob["t58"]["terms"][g][src][k]["mean"] for k in keys]
                else:
                    rr_ = [t for t in tags if g in rob[t]["terms"]]
                    vals = [med([rob[t]["terms"][g][src][k]["mean"] for t in rr_]) for k in keys]
                L.append(f"| {who} | {g} | {src} | " + " | ".join(f"{v:.3g}" for v in vals) + " |")
    L.append("")
    L.append("## H2. Peak 1 s mean of the hinge (isaac source), walking: max over the run (how hard one excursion bites)")
    L.append("| run | " + " | ".join(f"H{int(100 * a):02d} max 1 s" for a in ALPHAS) + " | H60 p99 per sample |")
    L.append("|---|" + "---|" * (len(ALPHAS) + 1))
    for t in tags:
        if "walk" not in rob[t]["terms"]:
            continue
        T = rob[t]["terms"]["walk"]["isaac"]
        L.append(f"| {t} | " + " | ".join(f"{T[f'H{int(100 * a):02d}']['max1s']:.3g}" for a in ALPHAS) + f" | {T['H60']['p99']:.3g} |")
    L.append("")
    L.append("## H3. Which joints pay the hinge (isaac source, walking): mean per sample per joint, median over runs")
    L.append("| alpha | " + " | ".join(SHORT[j] for j in J12) + " |")
    L.append("|---|" + "---|" * NJ)
    for a in ALPHAS:
        k = f"H{int(100 * a):02d}"
        L.append(f"| {a} | " + " | ".join(f"{med([rob[t]['hinge_by_joint_walk'][k][SHORT[j]] for t in tags]):.2g}" for j in J12) + " |")
    L.append("")
    # the sim's hinge / L2 on frame demand, robot frames vs sim frames
    for kind in ("d6", "zero"):
        ts_ = [t for t in tags if (kind, t) in sim]
        if not ts_:
            continue
        L.append(f"## H4-{kind}. Hinge and L2 on the FRAME demand kp (u_k - q_k), robot frames / sim '{kind}' frames, median over {' '.join(ts_)}")
        kk = ["H40", "H50", "H60", "H70", "L2"]
        L.append("| phase | " + " | ".join(kk) + " |")
        L.append("|---|" + "---|" * len(kk))
        for g in ("quiet", "stop", "fwd", "side", "turn", "walk"):
            rr_ = [t for t in ts_ if g in sim[(kind, t)]["sim"]["terms"] and g in sim[(kind, t)]["robot_frames"]["terms"]]
            if not rr_:
                continue
            L.append(f"| {g} | " + " | ".join(f"{med([sim[(kind, t)]['robot_frames']['terms'][g][k] for t in rr_]):.3g} / {med([sim[(kind, t)]['sim']['terms'][g][k] for t in rr_]):.3g}" for k in kk) + " |")
        L.append("")
    L.append("## I. Power during the cap episodes: mean |tau dq| (W) of the joint while ITS demand is past 0.6 x tau_lim, vs all walking; mean |dq| rad/s; the share of walking time and of walking energy (P13) inside any binding tick")
    L.append("| run | P13 walking W | P13 while any joint binds W | time share % / energy share % | LhR own W walk / bind | RhR | LaR | RaR | LhR mean abs dq walk / bind | RhR |")
    L.append("|---|---|---|---|---|---|---|---|---|---|")
    fm = lambda v: f"{v:.1f}" if v is not None else "-"
    for t in tags:
        b = rob[t]["power_in_bind"]
        L.append(f"| {t} | {b['P13_walk']:.0f} | {fm(b['P13_any_bind'])} | {100 * b['time_share_any_bind']:.2f} / {100 * b['energy_share_any_bind']:.1f} | " + " | ".join(f"{fm(b[SHORT[j] + '_own_walk'])} / {fm(b[SHORT[j] + '_own_bind'])}" for j in (2, 8, 5, 11))
                 + " | " + " | ".join(f"{fm(b[SHORT[j] + '_absdq_walk'])} / {fm(b[SHORT[j] + '_absdq_bind'])}" for j in (2, 8)) + " |")
    L.append("")
    L.append("## J. The cost of ONE episode under the demand hinge: integral of (|kp (u - q)| / tau_lim - alpha)^2 dt over the episode (s); pooled over the runs")
    L.append("| alpha | joint | episodes (8 runs) | median s | p95 s | max s (run) | sum over 1072 s of walk, s |")
    L.append("|---|---|---|---|---|---|---|")
    for a in ("H50", "H60", "H70"):
        for j in (2, 8, 5, 11, 4, 10, 3, 9):
            v = {t: rob[t]["ep_cost"][a][SHORT[j]] for t in tags if SHORT[j] in rob[t]["ep_cost"][a]}
            if not v:
                continue
            tm = max(v, key=lambda t: v[t]["max_s"])
            L.append(f"| {a[1:]} | {SHORT[j]} | {sum(x['n'] for x in v.values())} | {med([x['med_s'] for x in v.values()]):.2g} | {med([x['p95_s'] for x in v.values()]):.2g} | "
                     f"{v[tm]['max_s']:.2g} ({tm}) | {sum(x['sum_s'] for x in v.values()):.3g} |")
    L.append("")
    open(os.path.join(OUT, "summary_tables.md"), "w").write("\n".join(L) + "\n")
    print("\n".join(L))

    # ── figures ──
    def style(ax):
        ai._ax_style(ax)

    # fig 1: per joint p99 and max demanded / limit: robot 1 kHz, robot frames, sim zero, sim d6 (median p99, max of max)
    fig, axs = plt.subplots(2, 1, figsize=(13, 7.2), sharex=True, facecolor=SURF)
    x = np.arange(NJ)
    for ax, stat in zip(axs, ("p99", "max")):
        style(ax)
        series = [(f"robot, 1 kHz, {len(tags)} runs", C_ROB, [((med if stat == "p99" else max)([rob[t]["joints"][j]["dem"][stat] for t in tags])) / LIM[j] for j in J12]),
                  (f"sim d6 (12 ms wire delay), 50 Hz frames, {sum(1 for t in tags if ('d6', t) in sim)} runs", C_D6, [(med if stat == "p99" else max)([sim[("d6", t)]["sim"]["joints"][j][stat] for t in tags if ("d6", t) in sim]) for j in J12]),
                  (f"sim zero (4 ms, the exam rig), 50 Hz frames, {sum(1 for t in tags if ('zero', t) in sim)} runs", C_SIM, [(med if stat == "p99" else max)([sim[("zero", t)]["sim"]["joints"][j][stat] for t in tags if ("zero", t) in sim]) for j in J12])]
        rf = [(med if stat == "p99" else max)([sim[("d6", t)]["robot_frames"]["joints"][j][stat] for t in tags if ("d6", t) in sim]) for j in J12]
        w = 0.27
        for i, (lab, col, v) in enumerate(series):
            ax.bar(x + (i - 1) * w, v, w * 0.92, color=col, label=lab)
        ax.scatter(x - w, rf, marker="_", s=180, color=INK, lw=1.6, label="robot, 50 Hz frames (same definition as the sim)", zorder=3)
        ax.axhline(0.6, color=INK2, lw=0.9, ls="--")
        ax.axhline(1.0, color=INK2, lw=0.9)
        ax.text(NJ - 0.45, 0.62, "Bridge cap 0.6", color=INK2, fontsize=8, ha="right")
        ax.text(NJ - 0.45, 1.02, "training limit 1.0", color=INK2, fontsize=8, ha="right")
        ax.set_ylabel(f"demanded {stat} / tau_lim", color=INK2, fontsize=9)
        ax.set_title(("p99 (median over runs)" if stat == "p99" else "max (max over runs)") + " of |kp (u - q)| / tau_lim, walking", color=INK, fontsize=10, loc="left")
    axs[0].legend(fontsize=8, frameon=False, ncol=2, loc="upper left")
    axs[1].set_xticks(x)
    axs[1].set_xticklabels([f"{SHORT[j]}\n{LIM[j]:.0f} Nm" for j in J12], fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "fig1_demand_vs_limit.png"), dpi=130, facecolor=SURF)
    plt.close(fig)

    # fig 2: share of walking time above 0.6 (cap binding), robot 1 kHz vs sim rig.log ticks (zero + d6), per run, the 6 joints that bind
    jj = (2, 8, 5, 11, 4, 10, 3, 9)
    fig, axs = plt.subplots(2, 4, figsize=(15, 6.4), sharey=False, facecolor=SURF)
    for ax, j in zip(axs.ravel(), jj):
        style(ax)
        xx = np.arange(len(tags))
        a = [100 * rob[t]["joints"][j]["bind_share"] for t in tags]
        b = [100 * simall[("zero", t)]["cap_share"][j] if ("zero", t) in simall else 0.0 for t in tags]
        c = [100 * simall[("d6", t)]["cap_share"][j] if ("d6", t) in simall else 0.0 for t in tags]
        ax.bar(xx - 0.27, a, 0.25, color=C_ROB, label="robot")
        ax.bar(xx, b, 0.25, color=C_SIM, label="sim zero (4 ms)")
        ax.bar(xx + 0.27, c, 0.25, color=C_D6, label="sim d6 (12 ms)")
        ax.set_xticks(xx)
        ax.set_xticklabels(tags, fontsize=7, rotation=45)
        ax.set_title(NAMES[j], color=INK, fontsize=10, loc="left")
    axs[0, 0].set_ylabel("% of walking time demanded > 0.6 tau_lim", color=INK2, fontsize=9)
    axs[1, 0].set_ylabel("% of walking time demanded > 0.6 tau_lim", color=INK2, fontsize=9)
    axs[0, 0].legend(fontsize=8, frameon=False)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "fig2_time_above_cap.png"), dpi=130, facecolor=SURF)
    plt.close(fig)

    # fig 3: the overload question: 10 s moving mean of (tau / lim)^2 of the hip rolls over each run (demanded), vs the 07-15 incident
    fig, axs = plt.subplots(1, 2, figsize=(14, 4.2), facecolor=SURF, gridspec_kw={"width_ratios": [1.6, 1]})
    ax = axs[0]
    style(ax)
    peak = {t: max(max(rob[t]["i2t_series"][f"dem_{k}"]) for k in ("LhR", "RhR")) for t in tags}
    for t in sorted(tags, key=lambda t: -peak[t])[:3]:
        s_ = rob[t]["i2t_series"]
        for k, ls in (("LhR", "-"), ("RhR", ":")):
            ax.plot(s_["t"], s_[f"dem_{k}"], lw=1.4, ls=ls, color={0: C_ROB, 1: C_SIM, 2: C_D6}[sorted(tags, key=lambda t: -peak[t]).index(t)],
                    label=f"{t} {k} demanded")
    inc = (250.0 / 200.0) ** 2
    ax.axhline(inc, color=INK, lw=1)
    ax.text(5, inc * 0.92, "07-15 incident: 250 Nm on a hip roll for 35 s -> (1.25)^2 = 1.56", color=INK, fontsize=8, va="top")
    ax.axhline(0.36, color=INK2, lw=0.8, ls="--")
    ax.text(5, 0.38, "0.6^2 = 0.36 (a hold at the cap)", color=INK2, fontsize=8)
    ax.set_yscale("log")
    ax.set_ylim(1e-3, 3)
    ax.set_xlabel("s since the policy switch", color=INK2, fontsize=9)
    ax.set_ylabel("10 s mean of (tau / tau_lim)^2", color=INK2, fontsize=9)
    ax.set_title("hip-roll I^2t over the walk, the 3 runs with the highest peak", color=INK, fontsize=10, loc="left")
    ax.legend(fontsize=7, frameon=False, ncol=2, loc="lower right")
    ax = axs[1]
    style(ax)
    tt = max(tags, key=lambda t: max(np.abs(rob[t]["trace"]["dem_LhR"] + rob[t]["trace"]["dem_RhR"])))
    tr = rob[tt]["trace"]
    tc = np.array(tr["t"])
    k = "LhR" if max(np.abs(tr["dem_LhR"])) >= max(np.abs(tr["dem_RhR"])) else "RhR"
    ax.plot(tc - tc[len(tc) // 2], tr[f"dem_{k}"], color=C_SIM, lw=1.4, label=f"demanded kp (u - q), {k}")
    ax.plot(tc - tc[len(tc) // 2], tr[f"rep_{k}"], color=C_ROB, lw=1.6, label=f"reported tau_est, {k}")
    for v, ls in ((120, "--"), (-120, "--"), (200, "-"), (-200, "-")):
        ax.axhline(v, color=INK2, lw=0.8, ls=ls)
    ax.set_xlabel(f"s around the largest hip-roll demand ({tt}, phase {tr['phase']})", color=INK2, fontsize=9)
    ax.set_ylabel("Nm", color=INK2, fontsize=9)
    ax.set_title("the largest episode: demand vs what the motor gave", color=INK, fontsize=10, loc="left")
    ax.legend(fontsize=8, frameon=False, loc="lower left")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "fig3_i2t_and_peak.png"), dpi=130, facecolor=SURF)
    plt.close(fig)

    # fig 4: candidate term means per phase (t58, isaac source) on a log scale, the hinge at four alphas + L2 + power
    if "t58" in rob:
        fig, ax = plt.subplots(1, 1, figsize=(12, 4.2), facecolor=SURF)
        style(ax)
        gs = [g for g in ("quiet", "stop", "fwd", "side", "turn", "walk") if g in rob["t58"]["terms"]]
        ks = ["H70", "H60", "H50", "H40", "L2"]
        cols = ["#6250d6", C_D6, C_SIM, C_ROB, "#a3a29d"]
        w = 0.16
        for i, (k, col) in enumerate(zip(ks, cols)):
            v = [max(rob["t58"]["terms"][g]["isaac"][k]["mean"], 1e-6) for g in gs]
            ax.bar(np.arange(len(gs)) + (i - 2) * w, v, w * 0.92, color=col, label=k.replace("H", "hinge alpha 0.") if k != "L2" else "plain L2")
        ax.set_yscale("log")
        ax.set_ylim(1e-6, 30)
        for i, k in enumerate(ks):                                        # a zero mean has no bar on a log axis: say so
            for gi, g in enumerate(gs):
                if rob["t58"]["terms"][g]["isaac"][k]["mean"] < 1e-6:
                    ax.text(gi + (i - 2) * w, 1.3e-6, "~0", ha="center", fontsize=7, color=INK2)
        ax.set_xticks(np.arange(len(gs)))
        ax.set_xticklabels(gs)
        ax.set_ylabel("mean per sample (income per s at weight 1)", color=INK2, fontsize=9)
        ax.set_title("t58 on the robot: what each candidate term would read, Isaac-equivalent torque (uncapped PD, clipped at tau_lim)", color=INK, fontsize=10, loc="left")
        ax.legend(fontsize=8, frameon=False, ncol=5, loc="upper left")
        fig.tight_layout()
        fig.savefig(os.path.join(OUT, "fig4_candidate_terms_t58.png"), dpi=130, facecolor=SURF)
        plt.close(fig)
    summ = {"robot": {t: {k: rob[t][k] for k in ("walk_s", "phase_s", "power", "terms", "balance")} for t in tags}}
    json.dump(summ, open(os.path.join(OUT, "summary.json"), "w"), indent=1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["robot", "sim", "report"])
    ap.add_argument("--tags", nargs="*", help=f"runs (default all): {' '.join(RUNS)}")
    args = ap.parse_args()
    {"robot": robot_cmd, "sim": sim_cmd, "report": report_cmd}[args.cmd](args)


if __name__ == "__main__":
    main()
