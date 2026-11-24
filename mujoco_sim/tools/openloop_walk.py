#!/usr/bin/env python3
"""openloop_walk.py <command> -- the OPEN-LOOP sim on WALKING windows: does the sim body lean like the robot's when its joints are forced
to the robot's measured joints (real2sim, 2026-11-24, after the closed-loop check of the fitted pitch-chain gap FAILED:
results/REPLAY_FITTED_2026-11-24.md)? Closed loop mixes geometry (offsets, mass, feet), the motors and the policy's reaction; open loop
keeps only the first. Same sim as tools/openloop_mscan.py (tools/replay_openloop.py joints mode: MuJoCo's python bindings in-process,
no rig), offsets / IMU offset in the same conventions (o_L = c + d/2, o_R = c - d/2; reported = true + offset; the IMU reads r0 / p0 deg
more than the torso).

WALKING window (from the tab log's command plan, aligned at the policy switch):
  block    consecutive plan segments of one phase (tools/replay_align.py phase: the dominant axis; wz weighs half a m/s), the phases fwd,
           back, left (vy > 0), right (vy < 0), turnL, turnR; a block with any segment commanding two axes at once ("combined") is left out
  windows  starts every 0.25 s from 1 s after the block starts, each 0.5 s long and inside the block; every window re-syncs the sim to the
           robot's full state at its start (OpenLoop.run_starts); the divergence sim - robot (IMU-equivalent roll / pitch, deg) is read
           at the HORIZONS 0.25 s and 0.5 s
Objective of a bag: J = mean over its walking windows of |d_roll| + |d_pitch| at 0.5 s (J25 at 0.25 s); J_c = the same after the best
constant attitude shift (each axis minus its median); per phase the mean SIGNED roll / pitch divergence. Lean into a sideways step:
A = (mean over right-vy windows - mean over left-vy windows) / 2, for the robot's roll (minus its balance median) and for the divergence.
Kinematic check per window (no physics): the STANCE foot's FK roll / pitch (zero offsets, IMU attitude; stance = the lower foot), mean
over the window -- 0 when the measured joints put a flat stance foot under the measured attitude.

Commands (results cached per bag in logs/replay/openloop/mscan/walk/cache/<bag>.jsonl; only missing evaluations run; -j 6):
  windows   the rule -> walk/windows/<bag>.json + the per-phase robot lean and stance-foot FK table
  signed    zero / P6 / the stand fit (ankle_pitch_d -0.095 + IMU +0.10 / -0.97): the per-phase signed divergence + the lean-into-step part
  scan1     the 10 parameters alone (10 mrad; +-0.06, the pitch-chain d's down to -0.12) on all 8 walking bags
  fit       pooled fit on the 11-20 / 11-23 walking windows: ankle_pitch_d + IMU, then 10 joints + IMU (coordinate descent)
  heldout   the fitted sets on the four 11-24 walking bags
  report    csv / PNGs / tables (walk/report.md)
"""
import os

for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")

import argparse  # noqa: E402
import hashlib  # noqa: E402
import json  # noqa: E402
import math  # noqa: E402
import sys  # noqa: E402
import time  # noqa: E402
from concurrent.futures import ProcessPoolExecutor, as_completed  # noqa: E402

import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import openloop_mscan as om  # noqa: E402
import replay_align as ra  # noqa: E402
import replay_robot as rr  # noqa: E402

OUTD = os.path.join(om.OUTD, "walk")
TRAIN = om.TRAIN
HELD = ["1124_114159", "1124_160401_cover", "1124_161335_surg", "1124_161813_surg"]
BAGS_W = TRAIN + HELD
PHASES = ["fwd", "back", "left", "right", "turnL", "turnR"]
SKIP, STEP, LENGTH = 1.0, 0.25, 0.5
H25, H50 = 25, 50                       # record indices of the horizons 0.25 / 0.5 s (records every 10 ms from the sync)
JOBS = 6


def stand_fit():
    F = json.load(open(os.path.join(om.OUTD, "fit.json")))["apd_imu"]
    return F["p"], tuple(F["imu"])


# ── the walking windows ──────────────────────────────────────────────────────────────────────────────────────────────────────────
def blocks(segs):
    """consecutive segments of one phase merged; [phase, t0, t1, combined?]"""
    out = []
    for s in segs:
        p = ra.phase(s["vx"], s["vy"], s["wz"])
        comb = sum(1 for v in (s["vx"], s["vy"], s["wz"]) if v) >= 2
        if out and out[-1][0] == p:
            out[-1][2] = s["t0"] + s["dur"]
            out[-1][3] = out[-1][3] or comb
        else:
            out.append([p, s["t0"], s["t0"] + s["dur"], comb])
    return out


def cmd_windows(a):
    os.makedirs(os.path.join(OUTD, "windows"), exist_ok=True)
    kin = rr.Kin()
    for n in BAGS_W:
        R = rr.load_robot(om.bag_path(n))
        t, Q, _ = rr.robot_state(R, "inplace", kin=kin)
        _, _, t1 = om.grid_of(R, t)
        base = R["base"]
        rt, rro, rpi = R["rob_t"], R["rob_roll"], R["rob_pitch"]        # minus the tab log's balance median
        W = []
        for bi, (p, b0, b1, comb) in enumerate(blocks(R["plan"]["segments"])):
            if p not in PHASES or comb:
                continue
            s = b0 + SKIP
            while s + LENGTH <= min(b1, t1) + 1e-9:
                m = (rt >= s) & (rt < s + LENGTH)
                mk = (t >= s) & (t < s + LENGTH)
                st = []
                for q in Q[mk][::2]:
                    f = om.foot_lean(kin, q[3:7], q[7:])
                    i = 0 if f[0][2] < f[1][2] else 1                       # the lower foot stands
                    st.append((f[i][0], f[i][1], i))
                st = np.array(st)
                W.append({"t0": round(float(s), 3), "phase": p, "block": bi, "rob_roll": float(rro[m].mean()), "rob_pitch": float(rpi[m].mean()),
                          "stance_roll": float(st[:, 0].mean()), "stance_pitch": float(st[:, 1].mean()), "right_stance": float(st[:, 2].mean())})
                s += STEP
        json.dump({"bag": n, "walk": R["walk"], "base": base, "rule": {"skip": SKIP, "step": STEP, "length": LENGTH}, "windows": W},
                  open(os.path.join(OUTD, "windows", n + ".json"), "w"), indent=0)
    print("| bag | windows per phase | robot roll per phase (deg, minus balance median) | stance-foot FK roll per phase (deg) |")
    print("|---|---|---|---|")
    for n in BAGS_W:
        W = wins(n)
        f = lambda key: " ".join(f"{p} {np.mean([w[key] for w in W if w['phase'] == p]):+.2f}" for p in PHASES if any(w["phase"] == p for w in W))
        print(f"| {n} | " + " ".join(f"{p} {sum(1 for w in W if w['phase'] == p)}" for p in PHASES if any(w['phase'] == p for w in W))
              + f" | {f('rob_roll')} | {f('stance_roll')} |")
    return 0


_W = {}


def wins(n):
    if n not in _W:
        _W[n] = json.load(open(os.path.join(OUTD, "windows", n + ".json")))["windows"]
    return _W[n]


def starts_of(n):
    return [w["t0"] for w in wins(n)]


# ── evaluation ───────────────────────────────────────────────────────────────────────────────────────────────────────────────────
def _job(name, starts, items):
    import replay_openloop as ro
    R0 = rr.load_robot(om.bag_path(name))
    out = []
    for key, p, imu in items:
        R = om.imu_corrected(R0, *imu)
        ol = ro.OpenLoop(R, q_off=om.vector(p), quiet=True)
        S, F = ol.run_starts(starts, LENGTH)
        D = S[:, :, :2] - S[:, :, 2:]                                       # sim - robot, deg
        out.append({"key": key, "p": p, "imu": list(imu), "st": hashlib.md5(str(starts).encode()).hexdigest()[:10],
                    "r25": np.round(D[:, H25, 0], 5).tolist(), "p25": np.round(D[:, H25, 1], 5).tolist(),
                    "r50": np.round(D[:, H50, 0], 5).tolist(), "p50": np.round(D[:, H50, 1], 5).tolist(),
                    "sr50": np.round(S[:, H50, 0] - S[:, 0, 0], 5).tolist(), "fall": F.astype(int).tolist()})
    return name, out


_C = {}


def cache(n):
    if n not in _C:
        f = os.path.join(OUTD, "cache", n + ".jsonl")
        sh = hashlib.md5(str(starts_of(n)).encode()).hexdigest()[:10]
        C = {}
        if os.path.exists(f):
            for line in open(f):
                try:
                    e = json.loads(line)
                except json.JSONDecodeError:
                    continue
                if e["st"] == sh:
                    C[e["key"]] = e
        _C[n] = C
    return _C[n]


def norm(p, imu):
    return {k: round(float(v), 5) for k, v in p.items() if abs(v) > 5e-7}, (round(float(imu[0]), 3), round(float(imu[1]), 3))


def ensure(reqs, jobs=JOBS, chunk=4):
    todo = {}
    for n, p, imu in reqs:
        p, imu = norm(p, imu)
        k = om.key_of(p, imu)
        if k not in cache(n):
            todo.setdefault(n, {})[k] = (k, p, imu)
    total = sum(len(v) for v in todo.values())
    if not total:
        return
    os.makedirs(os.path.join(OUTD, "cache"), exist_ok=True)
    chunk = max(1, min(chunk, math.ceil(total / jobs)))
    tasks = []
    for n, items in todo.items():
        it = list(items.values())
        for i in range(0, len(it), chunk):
            tasks.append((n, starts_of(n), it[i:i + chunk]))
    print(f"[ensure] {total} evaluations in {len(tasks)} tasks, {jobs} processes", flush=True)
    import multiprocessing as mp
    done, wall = 0, time.time()
    with ProcessPoolExecutor(jobs, mp_context=mp.get_context("spawn")) as ex:
        for fu in as_completed([ex.submit(_job, *t) for t in tasks]):
            n, out = fu.result()
            with open(os.path.join(OUTD, "cache", n + ".jsonl"), "a") as f:
                for e in out:
                    f.write(json.dumps(e) + "\n")
                    cache(n)[e["key"]] = e
            done += len(out)
            el = time.time() - wall
            print(f"[ensure] {done}/{total} ({el:.0f} s, ~{el / done * (total - done):.0f} s left)", flush=True)


def stats(n, p, imu=(0.0, 0.0), h="50", phases=None):
    p, imu = norm(p, imu)
    e = cache(n).get(om.key_of(p, imu))
    if e is None:
        return None
    W = wins(n)
    sel = np.array([phases is None or w["phase"] in phases for w in W])
    if not sel.any():
        return None
    dr, dp = np.array(e["r" + h])[sel], np.array(e["p" + h])[sel]
    out = {"J": float(np.mean(np.abs(dr) + np.abs(dp))), "Jc": float(np.mean(np.abs(dr - np.median(dr)) + np.abs(dp - np.median(dp)))),
           "roll": float(dr.mean()), "pitch": float(dp.mean()), "n": int(sel.sum()), "falls": int(np.array(e["fall"])[sel].sum())}
    for ph in PHASES:
        m = np.array([w["phase"] == ph for w in W]) & sel
        if m.any():
            out["roll_" + ph] = float(np.array(e["r" + h])[m].mean())
            out["pitch_" + ph] = float(np.array(e["p" + h])[m].mean())
            out["n_" + ph] = int(m.sum())
    return out


def pooled(names, p, imu=(0.0, 0.0), key="J", h="50"):
    S = [stats(n, p, imu, h) for n in names]
    return None if any(s is None for s in S) else float(np.mean([s[key] for s in S]))


def lean(n, key, p=None, imu=(0.0, 0.0), h="50"):
    """(right - left) / 2 of the robot's mean roll (key 'rob') or of the signed roll divergence (key 'div') over the vy windows"""
    W = wins(n)
    if key == "rob":
        r = [w["rob_roll"] for w in W if w["phase"] == "right"]
        l_ = [w["rob_roll"] for w in W if w["phase"] == "left"]
    elif key == "stance":
        r = [w["stance_roll"] for w in W if w["phase"] == "right"]
        l_ = [w["stance_roll"] for w in W if w["phase"] == "left"]
    else:
        s = stats(n, p, imu, h)
        if s is None or "roll_right" not in s or "roll_left" not in s:
            return None
        return (s["roll_right"] - s["roll_left"]) / 2
    return (np.mean(r) - np.mean(l_)) / 2 if r and l_ else None


# ── commands ─────────────────────────────────────────────────────────────────────────────────────────────────────────────────────
def base_sets():
    sp, si = stand_fit()
    return [("zero", {}, (0.0, 0.0)), ("P6", om.P6, (0.0, 0.0)), ("stand fit", sp, si)]


def cmd_signed(a):
    ensure([(n, p, m) for n in BAGS_W for _, p, m in base_sets()], a.j)
    print_signed()
    return 0


def print_signed(L=None):
    P = (lambda s="": L.append(s)) if L is not None else print
    for h, hl in (("50", "0.5 s"), ("25", "0.25 s")):
        P(f"#### Signed ROLL divergence sim - robot per phase at {hl} (deg; + = the sim more right side down than the robot); robot roll per "
          "phase (minus its balance median) in brackets")
        P()
        P("| bag | set | J | " + " | ".join(PHASES) + " | lean into step: robot | divergence |")
        P("|---|---|---|" + "---|" * (len(PHASES) + 2))
        for n in BAGS_W:
            W = wins(n)
            for lab, p, m in base_sets():
                s = stats(n, p, m, h)
                cells = []
                for ph in PHASES:
                    if "roll_" + ph in s:
                        rob = np.mean([w["rob_roll"] for w in W if w["phase"] == ph])
                        cells.append(f"{s['roll_' + ph]:+.2f} ({rob:+.2f}, n {s['n_' + ph]})")
                    else:
                        cells.append("—")
                lr, ld = lean(n, "rob"), lean(n, "div", p, m, h)
                P(f"| {n} | {lab} | {s['J']:.2f} | " + " | ".join(cells) + f" | {'—' if lr is None else f'{lr:+.2f}'} | "
                  f"{'—' if ld is None else f'{ld:+.2f}'} |")
        P()


def scan1_values(p):
    lo = -0.12 if p in om.PITCH_D else -0.06
    return om.grid(lo, 0.06, 0.01)


def cmd_scan1(a):
    ensure([(n, {p: v}, (0, 0)) for n in BAGS_W for p in om.PARAMS for v in scan1_values(p)], a.j)
    return 0


def curve1(n, p, key="J", h="50"):
    out = []
    for v in scan1_values(p):
        s = stats(n, {p: v}, (0, 0), h)
        if s:
            out.append((v, s))
    return out


def coord(names, params, start, imu0, imu_free=True, steps=(0.01, 0.005), imu_steps=(0.2, 0.1), jobs=JOBS, max_moves=10, log=None):
    cur, imu = dict(start), tuple(imu0)
    for li, st in enumerate(steps):
        ist = imu_steps[li]
        for _ in range(max_moves):
            cands = [(dict(cur), imu)]
            for p in params:
                for sg in (-1, 1):
                    c = dict(cur); c[p] = round(c.get(p, 0.0) + sg * st, 4)
                    cands.append((c, imu))
            if imu_free:
                for i in (0, 1):
                    for sg in (-1, 1):
                        mm = list(imu); mm[i] = round(mm[i] + sg * ist, 3)
                        cands.append((dict(cur), tuple(mm)))
            ensure([(n, c, m) for n in names for c, m in cands], jobs)
            vals = sorted(((pooled(names, c, m), i) for i, (c, m) in enumerate(cands)), key=lambda v: v[0])
            base = pooled(names, cur, imu)
            if log is not None:
                log.append({"step": st, "J": base, "cur": dict(cur), "imu": list(imu)})
            if vals[0][0] < base - 1e-6:
                cur, imu = cands[vals[0][1]]
                print(f"[fit] step {st * 1e3:.0f} mrad: J {base:.4f} -> {vals[0][0]:.4f} ({om.key_of(*norm(cur, imu))})", flush=True)
            else:
                print(f"[fit] step {st * 1e3:.0f} mrad: J {base:.4f} (no improving move)", flush=True)
                break
    return dict(cur), tuple(imu), pooled(names, cur, imu)


def cmd_fit(a):
    out = {}
    save = lambda: json.dump(out, open(os.path.join(OUTD, "fit.json"), "w"), indent=1)
    sp, si = stand_fit()
    log = []
    r = coord(TRAIN, ["ankle_pitch_d"], sp, si, jobs=a.j, log=log)
    out["apd_imu"] = {"p": r[0], "imu": list(r[1]), "J": r[2], "log": log}
    print(f"[fit] walking: ankle_pitch_d + IMU -> {om.key_of(*norm(r[0], r[1]))} J {r[2]:.4f}", flush=True)
    save()
    log = []
    r = coord(TRAIN, om.PARAMS, out["apd_imu"]["p"], tuple(out["apd_imu"]["imu"]), jobs=a.j, log=log, max_moves=a.max_moves)
    out["joints10_imu"] = {"p": r[0], "imu": list(r[1]), "J": r[2], "log": log}
    print(f"[fit] walking: 10 joints + IMU -> {om.key_of(*norm(r[0], r[1]))} J {r[2]:.4f}", flush=True)
    save()
    return 0


def fit_sets():
    sets = base_sets()
    f = os.path.join(OUTD, "fit.json")
    if os.path.exists(f):
        F = json.load(open(f))
        for k, lab in (("apd_imu", "walk fit: ankle_pitch_d + IMU"), ("joints10_imu", "walk fit: 10 joints + IMU")):
            if k in F:
                sets.append((lab, F[k]["p"], tuple(F[k]["imu"])))
    return sets


def cmd_heldout(a):
    ensure([(n, p, m) for n in BAGS_W for _, p, m in fit_sets()], a.j)
    return 0


def cmd_report(a):
    import matplotlib
    matplotlib.use("Agg")
    L = []
    P = lambda s="": L.append(s)
    P("### Walking windows per bag (rule: blocks of one phase, starts every 0.25 s from 1 s into the block, 0.5 s long)")
    P()
    P("| bag | walk policy | windows per phase | robot roll per phase (deg, minus balance median) | stance-foot FK roll per phase (deg) | "
      "lean into step (right - left) / 2: robot / stance-foot FK |")
    P("|---|---|---|---|---|---|")
    for n in BAGS_W:
        W = wins(n)
        ph = [p for p in PHASES if any(w["phase"] == p for w in W)]
        f = lambda key: " ".join(f"{p} {np.mean([w[key] for w in W if w['phase'] == p]):+.2f}" for p in ph)
        lr, ls = lean(n, "rob"), lean(n, "stance")
        P(f"| {n} | {json.load(open(os.path.join(OUTD, 'windows', n + '.json')))['walk']} | " + " ".join(f"{p} {sum(1 for w in W if w['phase'] == p)}" for p in ph)
          + f" | {f('rob_roll')} | {f('stance_roll')} | " + ("—" if lr is None else f"{lr:+.2f} / {ls:+.2f}") + " |")
    P()
    print_signed(L)
    # 1-D
    have1 = all(len(curve1(n, p)) >= 5 for n in BAGS_W for p in om.PARAMS)
    if have1:
        summ = {}
        for key in ("J", "Jc"):
            P(f"#### 1-D minima on walking windows ({key} at 0.5 s; mrad; brackets = depth vs zero; * = scan edge)")
            P()
            P("| parameter | " + " | ".join(BAGS_W) + " | train spread | all spread |")
            P("|---|" + "---|" * (len(BAGS_W) + 2))
            for p in om.PARAMS:
                xs = {}
                cells = []
                for n in BAGS_W:
                    cur = [(x, s) for x, s in curve1(n, p)]
                    y = np.array([s[key] for _, s in cur]); x = np.array([v for v, _ in cur])
                    i = int(np.argmin(y))
                    z0 = stats(n, {}, (0, 0))[key]
                    xs[n] = x[i]
                    cells.append(f"{x[i] * 1e3:+.0f}{'*' if i in (0, len(x) - 1) else ''} ({100 * (y[i] / z0 - 1):+.0f} %)")
                summ.setdefault(key, {})[p] = {k: float(v) for k, v in xs.items()}
                tr = [xs[n] for n in TRAIN]
                P(f"| {p} | " + " | ".join(cells) + f" | {1e3 * (max(tr) - min(tr)):.0f} | {1e3 * (max(xs.values()) - min(xs.values())):.0f} |")
            P()
        json.dump(summ, open(os.path.join(OUTD, "scan1_summary.json"), "w"), indent=1)
        for key in ("J", "Jc"):
            plot_overview(os.path.join(OUTD, f"walk_scan1_overview{'' if key == 'J' else '_Jc'}.png"), key)
    # held-out
    P("#### Sets on all walking bags (J at 0.5 s; the 11-24 bags are held out for the walk fits)")
    P()
    P("| set | parameters (mrad; IMU deg) | " + " | ".join(BAGS_W) + " | pooled train | held-out mean |")
    P("|---|---|" + "---|" * (len(BAGS_W) + 2))
    for lab, p, m in fit_sets():
        S = [stats(n, p, m) for n in BAGS_W]
        if any(s is None for s in S):
            continue
        desc = ", ".join(f"{k} {v * 1e3:+.1f}" for k, v in sorted(p.items()) if abs(v) > 5e-7) or "0"
        if m[0] or m[1]:
            desc += f"; IMU {m[0]:+.2f} / {m[1]:+.2f}"
        P(f"| {lab} | {desc} | " + " | ".join(f"{s['J']:.3f}" for s in S)
          + f" | {pooled(TRAIN, p, m):.3f} | {np.mean([stats(n, p, m)['J'] for n in HELD]):.3f} |")
    P()
    plot_signed(os.path.join(OUTD, "walk_signed_roll.png"))
    txt = "\n".join(L)
    open(os.path.join(OUTD, "report.md"), "w").write(txt + "\n")
    print(txt)
    return 0


def plot_overview(path, key):
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(2, 5, figsize=(17, 7.4), dpi=120, facecolor=om.SURFACE, sharey=True)
    styles = {n: (om.SLOTS[i], om.MARKS[i]) for i, n in enumerate(BAGS_W)}
    for ax, p in zip(axs.T.ravel(), om.PARAMS):
        om._axes(ax)
        ax.axvline(0.0, color=om.MUTED, lw=0.8, ls="--")
        ax.axhline(1.0, color=om.MUTED, lw=0.8)
        for n in BAGS_W:
            cur = curve1(n, p)
            j0 = stats(n, {}, (0, 0))["J"]
            col, mk = styles[n]
            ax.plot([x * 1e3 for x, _ in cur], [s[key] / j0 for _, s in cur], color=col, lw=1.8, marker=mk, ms=3,
                    ls="-" if n in TRAIN else "--", label=n + (" (held out)" if n in HELD else ""))
        ax.set_title(p, color=om.INK, fontsize=11, loc="left")
    for ax in axs[:, 0]:
        ax.set_ylabel(("J" if key == "J" else "J_c") + " / J at zero offsets", color=om.INK2, fontsize=10)
    for ax in axs[1, :]:
        ax.set_xlabel("offset [mrad]", color=om.INK2, fontsize=10)
    axs[0, 0].set_ylim(0.3, 2.0)
    h, lab = axs[0, 0].get_legend_handles_labels()
    fig.legend(h, lab, frameon=False, fontsize=9.5, loc="upper left", bbox_to_anchor=(0.04, 0.945), ncol=4)
    fig.suptitle("WALKING windows (0.5 s horizon), each parameter alone: " + ("J" if key == "J" else "J_c (best constant attitude shift removed)")
                 + " relative to J at zero offsets (dashed = held-out 11-24 bags)", x=0.04, ha="left", fontsize=12, color=om.INK, fontweight="bold")
    fig.subplots_adjust(left=0.05, right=0.99, top=0.82, bottom=0.08, hspace=0.3, wspace=0.08)
    fig.savefig(path, facecolor=om.SURFACE)
    plt.close(fig)


def plot_signed(path):
    """per bag and phase: the robot's roll (minus its balance median) and the open-loop sim's roll at 0.5 s (robot + divergence), zero
    offsets vs the stand fit"""
    import matplotlib.pyplot as plt
    sets = base_sets()
    fig, axs = plt.subplots(2, 4, figsize=(17, 8), dpi=120, facecolor=om.SURFACE, sharey=True)
    cols = {"robot": om.INK, "zero": om.SLOTS[0], "P6": om.SLOTS[1], "stand fit": om.SLOTS[2]}
    for ax, n in zip(axs.ravel(), BAGS_W):
        om._axes(ax)
        ax.axhline(0.0, color=om.MUTED, lw=0.8)
        W = wins(n)
        ph = [p for p in PHASES if any(w["phase"] == p for w in W)]
        x = np.arange(len(ph))
        rob = [np.mean([w["rob_roll"] for w in W if w["phase"] == p]) for p in ph]
        ax.bar(x - 0.3, rob, 0.2, color=cols["robot"], label="robot roll")
        for j, (lab, p, m) in enumerate(sets):
            s = stats(n, p, m)
            ax.bar(x - 0.1 + 0.2 * j, [rob[i] + s["roll_" + q] for i, q in enumerate(ph)], 0.2, color=cols[lab], label=f"open-loop sim, {lab}")
        ax.set_xticks(x)
        ax.set_xticklabels(ph, fontsize=9, color=om.INK2)
        ax.set_title(n + (" (held out)" if n in HELD else ""), color=om.INK, fontsize=10, loc="left")
    for ax in axs[:, 0]:
        ax.set_ylabel("roll per phase [deg]\n(+ = right side down; minus balance median)", color=om.INK2, fontsize=9.5)
    h, lab = axs[0, 0].get_legend_handles_labels()
    fig.legend(h, lab, frameon=False, fontsize=10, loc="upper left", bbox_to_anchor=(0.04, 0.945), ncol=4)
    fig.suptitle("Walking: the robot's roll per phase vs the open-loop sim's 0.5 s after each re-sync (joints forced to the robot's)", x=0.04,
                 ha="left", fontsize=12, color=om.INK, fontweight="bold")
    fig.subplots_adjust(left=0.07, right=0.99, top=0.84, bottom=0.06, hspace=0.3, wspace=0.06)
    fig.savefig(path, facecolor=om.SURFACE)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("cmd", choices=("windows", "signed", "scan1", "fit", "heldout", "report"))
    ap.add_argument("-j", type=int, default=JOBS)
    ap.add_argument("--max-moves", type=int, default=10)
    a = ap.parse_args()
    os.makedirs(OUTD, exist_ok=True)
    return {"windows": cmd_windows, "signed": cmd_signed, "scan1": cmd_scan1, "fit": cmd_fit, "heldout": cmd_heldout,
            "report": cmd_report}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
