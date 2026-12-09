#!/usr/bin/env python3
"""fit_video.py -- a ~30 s MP4 of how a closed-loop plant fit (tools/plant_fit_cl.py search) converges (2026-12-07, refit g2).

Reads a COPY of the search's Optuna SQLite file (never the live one: `sqlite3 study_g2.db ".backup <copy>"` first) with plain
sqlite3, no Optuna, no simulator. Each frame shows the trials up to trial n (x = trial number):
  A  every trial's objective (obj = J + W x JG) as faint dots, the best-so-far objective and the J and JG of that best
  B  the best trial's value of a few parameters (dots = every trial's sample, dotted = the start), y = the search's own range
  C  the hanging-robot check of the start plant and of the current best: per joint and quantity |sim - robot| / tolerance
     (= sqrt of the JG entry, gantry_replay.gantry_score: an entry is ((sim - robot) / tolerance)^2, capped at 16)
  D  the six walks' J of the current best, beside the start plant's and n3best's
then the final frame held, then an end card: one gantry joint's recorded angle, robot vs the start plant vs the final best
(the sim recordings of tools/gantry_replay.py in logs/gantry_replay/<plant>_weld/; a plant whose replay is not there is left out).

  PY=~/miniconda3/envs/isaacsim/bin/python          # numpy + matplotlib (no optuna needed)
  sqlite3 logs/plant_fit_cl/study_g2.db ".backup logs/plant_fit_cl/video/study_g2_final.db"
  nice -n 19 $PY tools/fit_video.py --db logs/plant_fit_cl/video/study_g2_final.db --out logs/plant_fit_cl/video/g2_fit.mp4
  nice -n 19 $PY tools/fit_video.py --db ... --frame 196 --png /tmp/f.png        # one frame only (trial 196), no video
"""
import argparse
import ast
import datetime
import glob
import json
import math
import os
import sqlite3
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
FIT = os.path.join(ROOT, "logs", "plant_fit_cl")
GTY = os.path.join(ROOT, "logs", "gantry_replay")
RECS = os.path.expanduser("~/robot_recordings/gantry_2026-12-07")

# ── look: the dataviz reference palette (light), validated: slots 1-3 pass all-pairs CVD / normal-vision checks ──────────────
SURF, INK, INK2, GRID, AXIS = "#ffffff", "#191919", "#666666", "#e7e7e7", "#c2c2c2"
C1, C2, C3 = "#257de0", "#f47230", "#00b894"           # objective / J / JG (A); the current best's lines (B, end card) = C1
START = "#8c8c8c"                                       # the start plant (trial 0): neutral, it is a reference, not a series
RAMP = ["#cce3fd", "#b6d5f8", "#9dc8f7", "#84b9f3", "#6aabf1", "#519ced", "#338ced", "#257de0", "#2370cd", "#1b64be",
        "#1757ac", "#0f4a96", "#0e3d7e"]                # sequential blue 100 -> 700: |sim - robot| in tolerances, 0 -> 4
W, H, DPI = 1920, 1080, 100

# ── what the numbers are ──────────────────────────────────────────────────────────────────────────────────────────────────────
# parameter -> (plain name, unit, display factor, format)
PARAM = {"gain_knee": ("knee motor gain", "×", 1.0, "{:.3f}"), "gain_ankle": ("ankle motor gain", "×", 1.0, "{:.3f}"),
         "gain_hip": ("hip motor gain", "×", 1.0, "{:.3f}"), "damp_scale": ("joint damping", "× model", 1.0, "{:.3f}"),
         "fimp_ankle": ("ankle friction hold", "solimp d", 1.0, "{:.3f}"), "delay_ms": ("motor delay", "ms", 1.0, "{:.2f}"),
         "mass_torso": ("torso mass", "× model", 1.0, "{:.3f}"), "loss_hip": ("hip gear loss", "fraction", 1.0, "{:.3f}"),
         "loss_ka": ("knee + ankle gear loss", "fraction", 1.0, "{:.3f}"), "stic_hip": ("hip load stiction", "fraction", 1.0, "{:.3f}"),
         "com_x": ("torso CoM forward", "mm", 1e3, "{:.1f}"), "com_y": ("torso CoM left", "mm", 1e3, "{:.1f}"),
         "contact_tc": ("foot contact time constant", "ms", 1e3, "{:.2f}"), "flex_ap": ("ankle pitch flex", "mrad/Nm", 1e3, "{:.3f}"),
         "flex_ar": ("ankle roll flex", "mrad/Nm", 1e3, "{:.3f}"), "imu_pitch": ("IMU mount pitch", "deg", 180 / math.pi, "{:.2f}"),
         "imu_roll": ("IMU mount roll", "deg", 180 / math.pi, "{:.2f}"), "play_ap": ("ankle pitch play", "mrad", 1e3, "{:.2f}"),
         "play_ar": ("ankle roll play", "mrad", 1e3, "{:.2f}"), "play_hr": ("hip roll play", "mrad", 1e3, "{:.2f}")}
# the hanging-robot grid: rows in the leg's order, hip to ankle, left above right; columns = gantry_replay's quantities
JOINTS = ["L_hip_yaw", "R_hip_yaw", "L_hip_roll", "R_hip_roll", "L_hip_pitch", "R_hip_pitch", "L_knee", "R_knee",
          "L_ankle_pitch", "R_ankle_pitch", "L_ankle_roll", "R_ankle_roll", "torso"]
QTY = [("fric", "friction"), ("stick", "stick\nband"), ("g0", "low-freq\ngain"), ("fn", "natural\nfreq"), ("zeta", "damping\nratio")]
CAP = 4.0                                               # sqrt of the entry cap 16


def nice_joint(j):
    return "torso" if j == "torso" else ("left " if j[0] == "L" else "right ") + j[2:].replace("_", " ")


# ── data ──────────────────────────────────────────────────────────────────────────────────────────────────────────────────────
def load_study(db):
    """the copy -> (completed trials sorted by number, {state: count} of the rest, the search's parameter bounds)"""
    c = sqlite3.connect(f"file:{db}?mode=ro", uri=True)
    T, other = {}, {}
    for tid, n, st, v, t_done in c.execute("select t.trial_id, t.number, t.state, v.value, t.datetime_complete from trials t "
                                           "left join trial_values v on v.trial_id = t.trial_id"):
        if st != "COMPLETE" or v is None:
            other[st] = other.get(st, 0) + 1
            continue
        T[tid] = {"n": n, "obj": float(v), "done": t_done, "params": {}, "a": {}}
    for tid, k, v in c.execute("select trial_id, key, value_json from trial_user_attributes where key in ('J', 'JG', 'gantry', 'runs')"):
        if tid in T:
            T[tid]["a"][k] = json.loads(v)
    bounds = {}
    for tid, k, v, dj in c.execute("select trial_id, param_name, param_value, distribution_json from trial_params"):
        if tid in T:
            T[tid]["params"][k] = float(v)
        if k not in bounds:
            d = json.loads(dj)["attributes"]
            bounds[k] = (d["low"], d["high"])
    c.close()
    out = []
    for t in sorted(T.values(), key=lambda t: t["n"]):
        runs = t["a"].get("runs") or {}
        t["J"], t["JG"] = t["a"].get("J"), t["a"].get("JG")
        t["gantry"] = t["a"].get("gantry") or {}
        t["runJ"] = {r: o.get("J") for r, o in runs.items()}
        t["fell"] = sorted(r for r, o in runs.items() if o.get("sim_fall") is not None)
        t["dead"] = sorted(r for r, o in runs.items() if "error" in o)
        t["missing"] = [k for k in ("J", "JG", "gantry", "runs") if k not in t["a"]]
        del t["a"]
        out.append(t)
    return out, other, bounds


def local_hhmm(s):
    """Optuna's datetime_complete (UTC, naive) -> local HH:MM"""
    if not s:
        return "--:--"
    d = datetime.datetime.fromisoformat(s).replace(tzinfo=datetime.timezone.utc).astimezone()
    return d.strftime("%H:%M")


def gantry_score(table):
    """tools/gantry_replay.py gantry_score, the same lines (a copy so that this tool imports nothing the running search uses):
    -> (JG, {joint|quantity: entry}); entry = ((sim - robot) / tolerance)^2 capped at 16, JG = their mean"""
    SC = {"fric": ("rel", 0.15), "stick": ("rel", 0.15), "delay": ("abs", 1.5), "g0": ("abs", 0.05), "fn": ("rel", 0.07), "zeta": ("abs", 0.05)}
    E = {}
    for jn, v in table.items():
        R, S = v["robot"], v["sim"]
        keys = ["fric", "stick"]
        if jn != "torso" and (R["scale"] or 0) >= 0.99:
            keys.append("g0")
            if v["chirp_clean"] and (R["zeta"] or 9) < 0.5:
                keys += ["fn", "zeta"]
        for k in keys:
            if R[k] is None:
                continue
            kind, sc = SC[k]
            den = sc * abs(R[k]) if kind == "rel" else sc
            E[f"{jn}|{k}"] = 16.0 if S[k] is None or not math.isfinite(S[k]) else float(min(((S[k] - R[k]) / den) ** 2, 16.0))
    dl = [(v["sim"]["delay"], v["robot"]["delay"]) for v in table.values() if v["sim"]["delay"] is not None and v["robot"]["delay"] is not None]
    if dl:
        E["all|delay"] = float(min(((np.mean([a for a, _ in dl]) - np.mean([b for _, b in dl])) / 1.5) ** 2, 16.0))
    return (float(np.mean(list(E.values()))) if E else None), E


def load_reference(eval_json, weld_json):
    """n3best (today's exam plant): per-run J from its eval on the same runs, JG from its hanging table -> dict or None"""
    ref = {}
    if eval_json and os.path.exists(eval_json):
        J = json.load(open(eval_json))
        ref["runJ"] = {r: o.get("J") for r, o in J.get("runs", {}).items()}
        ref["J"] = J.get("J")
    if weld_json and os.path.exists(weld_json):
        ref["JG"], ref["entries"] = gantry_score(json.load(open(weld_json))["joints"])
    return ref or None


def run_labels():
    """run -> 'run  MM-DD policy' from plant_fit_cl.RUNS, read as text (no import)"""
    src = open(os.path.join(HERE, "plant_fit_cl.py")).read()
    for node in ast.parse(src).body:
        if isinstance(node, ast.Assign) and any(getattr(t, "id", "") == "RUNS" for t in node.targets):
            R = ast.literal_eval(node.value)
            out = {}
            for r, (stamp, _) in R.items():
                pol = stamp.split("_balance_", 1)[1] if "_balance_" in stamp else ""
                out[r] = (stamp[5:10], pol)
            return out
    return {}


def grid_of(entries):
    """JG entries -> [joints x quantities] of |sim - robot| / tolerance (NaN = not scored)"""
    G = np.full((len(JOINTS), len(QTY)), np.nan)
    for i, j in enumerate(JOINTS):
        for k, (q, _) in enumerate(QTY):
            e = entries.get(f"{j}|{q}")
            if e is not None:
                G[i, k] = math.sqrt(max(e, 0.0))
    return G


# ── the main figure ───────────────────────────────────────────────────────────────────────────────────────────────────────────
def style(plt):
    plt.rcParams.update({"font.family": ["Noto Sans", "DejaVu Sans"], "font.size": 11, "text.color": INK, "axes.edgecolor": AXIS,
                         "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2, "axes.linewidth": 1.0,
                         "xtick.major.size": 0, "ytick.major.size": 0, "axes.spines.top": False, "axes.spines.right": False,
                         "figure.facecolor": SURF, "axes.facecolor": SURF, "savefig.facecolor": SURF, "lines.solid_capstyle": "round",
                         "lines.solid_joinstyle": "round"})


def hgrid(ax):
    ax.grid(axis="y", color=GRID, lw=1.0)
    ax.set_axisbelow(True)


class Board:
    """every artist made once; frame(k) moves them to the state after the first k trials"""

    def __init__(self, T, bounds, ref, params, tag, ymax, W_g=1.0):
        import matplotlib.pyplot as plt
        from matplotlib.colors import ListedColormap, BoundaryNorm
        from matplotlib.lines import Line2D
        self.T, self.ref, self.params, self.ymax = T, ref, params, ymax
        self.x = np.array([t["n"] for t in T], float)
        self.obj = np.array([t["obj"] for t in T])
        self.inc = np.zeros(len(T), int)                    # index of the best trial among the first i + 1
        b = 0
        for i in range(len(T)):
            if T[i]["obj"] < T[b]["obj"]:
                b = i
            self.inc[i] = b
        t0 = next((t for t in T if t["n"] == 0), T[0])
        self.t0 = t0
        N = T[-1]["n"]
        xl = (-0.01 * N - 1, N * 1.01 + 1)
        fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI)
        self.fig = fig
        # title row
        fig.text(0.03, 0.958, f"Exam plant refit {tag} — {len(T)} trials", fontsize=24, weight="semibold", va="center")
        fig.text(0.03, 0.922, "H1-2 MuJoCo plant, CMA-ES over 20 parameters.  Objective = J (six robot walks replayed closed loop) "
                 "+ JG (13 hanging-robot joint tests); lower is better.", fontsize=12.5, color=INK2, va="center")
        self.st1 = fig.text(0.97, 0.958, "", fontsize=15, ha="right", va="center")
        self.st2 = fig.text(0.97, 0.922, "", fontsize=12.5, ha="right", va="center", color=INK2)

        # A ── objective per trial
        fig.text(0.03, 0.875, "A   Objective of every trial, and the best so far", fontsize=14, weight="semibold", va="center")
        ax = fig.add_axes([0.055, 0.525, 0.505, 0.255])
        self.axA = ax
        hgrid(ax)
        ax.set_xlim(*xl)
        ax.set_ylim(0, ymax)
        ax.set_xlabel("trial number", labelpad=2)
        ax.set_ylabel("score (dimensionless)")
        fa = dict(s=16, lw=0)
        self.dots = ax.scatter([], [], color=C1, alpha=0.28, **fa, zorder=2)
        self.fell = ax.scatter([], [], facecolors="none", edgecolors=C1, s=26, lw=1.1, alpha=0.75, zorder=2)
        self.off = ax.scatter([], [], marker="^", color=C1, s=40, lw=0, alpha=0.75, zorder=3, clip_on=False)
        self.lobj, = ax.step([], [], where="post", color=C1, lw=2.2, zorder=5)
        self.lJ, = ax.step([], [], where="post", color=C2, lw=2.2, zorder=5)
        self.lJG, = ax.step([], [], where="post", color=C3, lw=2.2, zorder=5)
        self.pobj = ax.scatter([], [], color=C1, s=64, edgecolors=SURF, linewidths=2, zorder=6)
        self.curA = ax.axvline(0, color=AXIS, lw=1.0, zorder=1)
        sJ, sJG = t0["J"], t0["JG"]
        ax.axhline(sJ, color=START, lw=1.2, ls=(0, (1, 2)), zorder=1)
        ax.axhline(sJG, color=START, lw=1.2, ls=(0, (1, 2)), zorder=1)
        bb = dict(boxstyle="square,pad=0.1", fc=SURF, ec="none", alpha=0.85)
        ax.text(xl[0] + 0.012 * (xl[1] - xl[0]), sJ + 0.06, f"start J {sJ:.3f}", fontsize=10, color=INK2, va="bottom", bbox=bb, zorder=4)
        ax.text(xl[0] + 0.012 * (xl[1] - xl[0]), sJG + 0.06, f"start JG {sJG:.3f}", fontsize=10, color=INK2, va="bottom", bbox=bb, zorder=4)
        hands = [Line2D([], [], color=C1, lw=0, marker="o", ms=5, alpha=0.5, label="one trial's objective"),
                 Line2D([], [], color=C1, lw=0, marker="o", ms=6, mfc="none", label="a simulated walk fell"),
                 Line2D([], [], color=C1, lw=0, marker="^", ms=7, label=f"off scale (> {ymax:g})"),
                 Line2D([], [], color=C1, lw=2.2, label="best objective so far"),
                 Line2D([], [], color=C2, lw=2.2, label="J of that best"), Line2D([], [], color=C3, lw=2.2, label="JG of that best"),
                 Line2D([], [], color=START, lw=1.2, ls=(0, (1, 2)), label="start plant (trial 0)")]
        if ref and ref.get("J") is not None:
            ax.axhline(ref["J"], color=INK2, lw=1.2, ls=(0, (5, 3)), zorder=1)
            ax.text(xl[0] + 0.55 * (xl[1] - xl[0]), ref["J"] - 0.07, f"n3best J {ref['J']:.3f}", fontsize=10, color=INK2, va="top",
                    ha="center", bbox=bb, zorder=4)
            hands.append(Line2D([], [], color=INK2, lw=1.2, ls=(0, (5, 3)), label="n3best (today's exam plant)"))
        ax.legend(handles=hands, ncol=4, loc="lower left", bbox_to_anchor=(-0.005, 1.0), frameon=False, fontsize=10.5,
                  handlelength=2.2, columnspacing=1.4, borderaxespad=0.2)
        if ref and ref.get("JG") is not None:
            ax.text(0.995, 0.985, f"n3best: JG {ref['JG']:.2f}, objective {ref['J'] + W_g * ref['JG']:.2f} (off scale)",
                    transform=ax.transAxes, fontsize=10, color=INK2, ha="right", va="top", bbox=bb, zorder=4)

        # D ── the walks of the current best
        fig.text(0.615, 0.875, "D   Walk fidelity J per robot walk (lower = closer to the robot)", fontsize=14, weight="semibold",
                 va="center")
        self.runs = [r for r in t0["runJ"]]
        lab = run_labels()
        axd = fig.add_axes([0.715, 0.545, 0.155, 0.27])
        self.axD = axd
        y = np.arange(len(self.runs))[::-1].astype(float)
        self.yD = y
        allJ = [t["runJ"].get(r) or 0 for t in (T[i] for i in set(self.inc)) for r in self.runs] + [t0["runJ"][r] for r in self.runs]
        if ref and ref.get("runJ"):
            allJ += [ref["runJ"].get(r) or 0 for r in self.runs]
        xm = min(max(allJ) * 1.08, 16.5)
        axd.set_xlim(0, xm)
        axd.set_ylim(-0.6, len(self.runs) - 0.4)
        axd.grid(axis="x", color=GRID, lw=1.0)
        axd.set_axisbelow(True)
        axd.spines["left"].set_visible(False)
        axd.set_yticks(y)
        axd.set_yticklabels([f"{r}  {lab.get(r, ('', ''))[0]}  {lab.get(r, ('', ''))[1]}" for r in self.runs], fontsize=10.5, color=INK)
        axd.tick_params(axis="x", labelsize=10)
        self.bars = axd.barh(y, [0] * len(y), height=0.42, color=C2, zorder=2)
        axd.scatter([t0["runJ"][r] for r in self.runs], y, marker="o", s=60, facecolors=SURF, edgecolors=START, lw=1.8, zorder=4)
        if ref and ref.get("runJ"):
            axd.scatter([ref["runJ"].get(r, np.nan) for r in self.runs], y, marker="|", s=260, color=INK2, lw=2.0, zorder=3)
        hd = [Line2D([], [], color=C2, lw=7, label="current best"),
              Line2D([], [], color=START, lw=0, marker="o", ms=7, mfc=SURF, mew=1.8, label="start plant")]
        if ref and ref.get("runJ"):
            hd.append(Line2D([], [], color=INK2, lw=0, marker="|", ms=14, mew=2.0, label="n3best"))
        fig.legend(handles=hd, ncol=3, loc="lower left", bbox_to_anchor=(0.61, 0.822), frameon=False, fontsize=10.5, handlelength=1.6,
                   columnspacing=1.2)
        # the numbers beside the bars: a small table (now / start / n3best)
        cx = [0.905, 0.94, 0.975]
        for xx, h in zip(cx, ("now", "start", "n3best" if ref and ref.get("runJ") else "")):
            fig.text(xx, 0.83, h, fontsize=10.5, color=INK2, ha="right", va="bottom")
        tr = axd.transData
        self.dnow = []
        for yy, r in zip(y, self.runs):
            yf = fig.transFigure.inverted().transform(tr.transform((0, yy)))[1]
            self.dnow.append(fig.text(cx[0], yf, "", fontsize=11, ha="right", va="center"))
            fig.text(cx[1], yf, f"{t0['runJ'][r]:.2f}", fontsize=11, ha="right", va="center", color=INK2)
            if ref and ref.get("runJ") and ref["runJ"].get(r) is not None:
                fig.text(cx[2], yf, f"{ref['runJ'][r]:.2f}", fontsize=11, ha="right", va="center", color=INK2)
        yb = fig.transFigure.inverted().transform(tr.transform((0, -0.6)))[1] - 0.045
        fig.add_artist(Line2D([0.88, 0.978], [yb + 0.02, yb + 0.02], color=AXIS, lw=1.0, transform=fig.transFigure))
        self.dmean = fig.text(cx[0], yb, "", fontsize=11, ha="right", va="center", weight="semibold")
        fig.text(cx[1], yb, f"{t0['J']:.3f}", fontsize=11, ha="right", va="center", color=INK2)
        if ref and ref.get("J") is not None:
            fig.text(cx[2], yb, f"{ref['J']:.3f}", fontsize=11, ha="right", va="center", color=INK2)
        fig.text(0.868, yb, "mean of the six = J", fontsize=10.5, ha="right", va="center", color=INK2)

        # B ── parameters of the current best (small multiples, one axis each)
        fig.text(0.03, 0.452, "B   Parameters of the current best", fontsize=14, weight="semibold", va="center")
        fig.text(0.03, 0.425, "line = the best trial's value so far,  dots = every trial's sample,  dotted = the start;  "
                 "y axis = the search's range", fontsize=10.5, color=INK2, va="center")
        nc = 3
        nr = int(math.ceil(len(params) / nc))
        x0, x1, y0, y1 = 0.055, 0.50, 0.07, 0.37
        gx, gy = 0.035, 0.07
        w = (x1 - x0 - gx * (nc - 1)) / nc
        h = (y1 - y0 - gy * (nr - 1)) / nr
        self.B = []
        for i, k in enumerate(params):
            r_, c_ = divmod(i, nc)
            a = fig.add_axes([x0 + c_ * (w + gx), y1 - (r_ + 1) * h - r_ * gy, w, h])
            nm, unit, f, fm = PARAM.get(k, (k, "", 1.0, "{:.4g}"))
            lo, hi = bounds.get(k, (min(t["params"][k] for t in T), max(t["params"][k] for t in T)))
            pad = 0.03 * (hi - lo) * f
            a.set_xlim(*xl)
            a.set_ylim(lo * f - pad, hi * f + pad)
            a.set_yticks([lo * f, (lo + hi) / 2 * f, hi * f])
            a.set_yticklabels([fm.format(v) for v in (lo * f, (lo + hi) / 2 * f, hi * f)], fontsize=9.5)
            a.tick_params(axis="x", labelsize=9.5)
            hgrid(a)
            if r_ == nr - 1:
                a.set_xlabel("trial number", fontsize=10, labelpad=1)
            else:
                a.set_xticklabels([])
            a.axhline(t0["params"][k] * f, color=START, lw=1.2, ls=(0, (1, 2)), zorder=1)
            sc = a.scatter([], [], color=INK2, s=5, lw=0, alpha=0.30, zorder=2)
            ln, = a.step([], [], where="post", color=C1, lw=2.0, zorder=4)
            cur = a.axvline(0, color=AXIS, lw=1.0, zorder=1)
            a.text(0.0, 1.05, f"{nm} ({unit})", transform=a.transAxes, fontsize=10.5, va="bottom", ha="left")
            val = a.text(1.0, 1.05, "", transform=a.transAxes, fontsize=11, va="bottom", ha="right", weight="semibold")
            self.B.append((k, f, fm, sc, ln, cur, val))

        # C ── the hanging-robot check, start vs current best
        fig.text(0.545, 0.452, "C   Hanging-robot check: |sim − robot| per joint and quantity, in tolerances", fontsize=14,
                 weight="semibold", va="center")
        cmap = ListedColormap(RAMP)
        norm = BoundaryNorm(np.linspace(0, CAP, len(RAMP) + 1), len(RAMP))
        self.cmap, self.norm = cmap, norm
        hx0, hw, hgap, hy0, hh = 0.63, 0.165, 0.02, 0.14, 0.235
        self.G0 = grid_of(t0["gantry"])
        self.axC = []
        self.cells = []
        for m in range(2):
            a = fig.add_axes([hx0 + m * (hw + hgap), hy0, hw, hh])
            a.set_xlim(-0.52, len(QTY) - 0.48)
            a.set_ylim(len(JOINTS) - 0.48, -0.52)
            for s in a.spines.values():
                s.set_visible(False)
            a.set_xticks(range(len(QTY)))
            a.set_xticklabels([q[1] for q in QTY], fontsize=9.5)
            a.xaxis.tick_top()
            a.set_yticks(range(len(JOINTS)))
            a.set_yticklabels([nice_joint(j) for j in JOINTS] if m == 0 else [], fontsize=10.5, color=INK)
            G = self.G0 if m == 0 else np.full_like(self.G0, np.nan)
            im = a.imshow(np.ma.masked_invalid(G), cmap=cmap, norm=norm, aspect="auto", interpolation="nearest", zorder=1)
            for i in range(len(JOINTS) + 1):                # the 2 px surface gap between cells
                a.axhline(i - 0.5, color=SURF, lw=2.5, zorder=2)
            for k in range(len(QTY) + 1):
                a.axvline(k - 0.5, color=SURF, lw=2.5, zorder=2)
            txt = [[a.text(k, i, "", ha="center", va="center", fontsize=9.5, zorder=3) for k in range(len(QTY))] for i in range(len(JOINTS))]
            for i in range(len(JOINTS)):
                for k in range(len(QTY)):
                    if np.isnan(self.G0[i, k]):
                        a.text(k, i, "·", ha="center", va="center", fontsize=11, color=AXIS, zorder=3)
            self.axC.append(a)
            self.cells.append((im, txt))
            self._fill(m, G)
        self.hC0 = fig.text(hx0 + hw / 2, 0.418, f"start plant (trial {t0['n']})", fontsize=11.5, ha="center", va="center",
                            weight="semibold")
        self.hC1 = fig.text(hx0 + hw + hgap + hw / 2, 0.418, "", fontsize=11.5, ha="center", va="center", weight="semibold")
        self.jg0 = fig.text(hx0 + hw / 2, hy0 - 0.008, self._jgtext(t0), fontsize=10.5, ha="center", va="top", color=INK2)
        self.jg1 = fig.text(hx0 + hw + hgap + hw / 2, hy0 - 0.008, "", fontsize=10.5, ha="center", va="top", color=INK2)
        cax = fig.add_axes([0.565, 0.072, 0.14, 0.014])
        cb = fig.colorbar(plt.cm.ScalarMappable(norm=norm, cmap=cmap), cax=cax, orientation="horizontal", ticks=[0, 1, 2, 3, 4])
        cb.outline.set_visible(False)
        cb.ax.set_xticklabels(["0", "1", "2", "3", "4+"], fontsize=9.5)
        cb.ax.tick_params(length=0, pad=2)
        fig.text(0.565, 0.092, "in tolerances: 0 = match, 4+ = capped", fontsize=9.5, color=INK2, va="bottom")
        fig.text(0.73, 0.098, "A number in a cell: one tolerance or more off;  · = not scored on that joint.\n"
                 "Tolerance: friction and stick band 15 %, low-freq gain 0.05,\nnatural freq 7 %, damping ratio 0.05.",
                 fontsize=9.5, color=INK2, va="top", linespacing=1.35)

        # footnotes
        # the torque-delay entry: one number for all joints; the rig rounds delay_ms to 2 ms steps (plant_fit_cl.rig_args)
        step = lambda t: 2 * int(math.floor(t["params"].get("delay_ms", float("nan")) / 2.0 + 0.5))   # noqa: E731
        D = [(t["gantry"]["all|delay"], step(t)) for t in T if "all|delay" in t["gantry"] and "delay_ms" in t["params"]]
        self.foot = fig.text(0.03, 0.012, "", fontsize=9.5, color=INK2, va="bottom")
        notes = []
        if D:
            vals = np.round([v for v, _ in D], 3)
            dmode = max(set(vals), key=list(vals).count)
            inm = [s for v, s in D if abs(v - dmode) < 1e-3]
            ne = max(len(t0["gantry"]), 1)
            notes.append(f"JG = mean of {ne} entries. Grid C leaves out the torque-delay entry (all joints together): {dmode:.2f} in "
                         f"{len(inm)} of {len(D)} trials" + (f", all at the rig's {inm[0]} ms delay step" if len(set(inm)) == 1 else "")
                         + f" (2 ms steps), so +{dmode / ne:.2f} on JG throughout")
            lo = min(D)
            if lo[0] < dmode - 1e-3:
                notes[-1] += f"; the best a trial got there: {lo[0]:.2f} at {lo[1]} ms"
            notes[-1] += "."
        fails = [t["n"] for t in T if t["dead"]]
        if fails:
            notes.append(f"Replays died in trials {', '.join(map(str, fails))}.")
        self.foot.set_text("   ".join(notes))

    def _jgtext(self, t):
        g = t["gantry"]
        return f"JG {t['JG']:.3f}" + (f"  (delay entry {g['all|delay']:.2f})" if "all|delay" in g else "")

    def _fill(self, m, G):
        im, txt = self.cells[m]
        im.set_data(np.ma.masked_invalid(G))
        for i in range(G.shape[0]):
            for k in range(G.shape[1]):
                v = G[i, k]
                t = txt[i][k]
                if np.isnan(v) or v < 1.0:
                    t.set_text("")
                    continue
                t.set_text(f"{v:.1f}" if v < CAP - 1e-9 else "4+")
                t.set_color(SURF if v >= 1.4 else INK)

    def frame(self, k):
        """state after the first k trials (k >= 1)"""
        T, x, obj = self.T, self.x[:k], self.obj[:k]
        b = self.inc[k - 1]
        tb = T[b]
        fellm = np.array([bool(t["fell"]) for t in T[:k]])
        offm = obj > self.ymax
        okm = ~offm & ~fellm
        self.dots.set_offsets(np.c_[x[okm], obj[okm]] if okm.any() else np.empty((0, 2)))
        fm = fellm & ~offm
        self.fell.set_offsets(np.c_[x[fm], obj[fm]] if fm.any() else np.empty((0, 2)))
        self.off.set_offsets(np.c_[x[offm], np.full(offm.sum(), self.ymax * 0.985)] if offm.any() else np.empty((0, 2)))
        ib = self.inc[:k]
        xs = np.r_[x, x[-1]]
        self.lobj.set_data(xs, np.r_[obj[ib], obj[ib[-1]]])
        self.lJ.set_data(xs, np.r_[[T[i]["J"] for i in ib], T[ib[-1]]["J"]])
        self.lJG.set_data(xs, np.r_[[T[i]["JG"] for i in ib], T[ib[-1]]["JG"]])
        imp = np.unique(ib)
        self.pobj.set_offsets(np.c_[self.x[imp], self.obj[imp]])
        self.curA.set_xdata([x[-1], x[-1]])
        n_now = T[k - 1]["n"]
        self.st1.set_text(f"trial {n_now}  ·  {k} of {len(T)} done  ·  finished {local_hhmm(T[k - 1]['done'])}")
        self.st2.set_text(f"current best: trial {tb['n']},  objective {tb['obj']:.3f} = J {tb['J']:.3f} + JG {tb['JG']:.3f}")
        # B
        for (kk, f, fm_, sc, ln, cur, val) in self.B:
            v = np.array([t["params"].get(kk, np.nan) for t in T[:k]]) * f
            sc.set_offsets(np.c_[x, v])
            vb = np.array([T[i]["params"].get(kk, np.nan) for i in ib]) * f
            ln.set_data(xs, np.r_[vb, vb[-1]])
            cur.set_xdata([x[-1], x[-1]])
            s = fm_.format(vb[-1])
            if kk == "delay_ms":
                s += f" (rig {2 * int(math.floor(vb[-1] / f / 2.0 + 0.5))})"
            val.set_text(s)
        # C
        if getattr(self, "_cb", None) != b:
            self._cb = b
            self._fill(1, grid_of(tb["gantry"]))
            self.hC1.set_text(f"current best (trial {tb['n']})")
            self.jg1.set_text(self._jgtext(tb))
        # D
        for bar, t_, r in zip(self.bars, self.dnow, self.runs):
            v = tb["runJ"].get(r)
            bar.set_width(v or 0)
            t_.set_text("" if v is None else f"{v:.2f}")
        self.dmean.set_text(f"{tb['J']:.3f}")

    def rgba(self):
        self.fig.canvas.draw()
        return np.asarray(self.fig.canvas.buffer_rgba()).copy()


# ── the end card: one hanging-robot joint, robot vs plants ───────────────────────────────────────────────────────────────────
def state_times(t_rx, ts_ms):
    """MovementModule/Utils/joint_excite.state_times: the Bridge's read time of each state sample on the recording's clock"""
    age = ((t_rx % 100.0) * 1000.0 - ts_ms + 100000.0) % 100000.0
    return t_rx - age / 1000.0 if np.median(age) < 200.0 else t_rx


def load_rec(path):
    z = np.load(path, allow_pickle=False)
    meta = json.loads(str(z["meta"]))
    j, c, s = meta["joint"], z["cmd"], z["state"]
    return meta, c, state_times(s[:, 0], s[:, 1]), s[:, 2 + j]


def pick_joint(T, best):
    """the joint whose hanging-check error fell most from the start to the final best (sum of its entries)"""
    t0 = next((t for t in T if t["n"] == 0), T[0])
    drop = {j: sum(t0["gantry"].get(f"{j}|{q}", 0) for q, _ in QTY) - sum(best["gantry"].get(f"{j}|{q}", 0) for q, _ in QTY) for j in JOINTS}
    return max(drop, key=drop.get), drop


def endcard(joint, plants, T, best, tag, recs):
    """-> (RGBA frame, note) or (None, why). plants: [(name, label, colour, dashed)] of logs/gantry_replay/<name>_weld/"""
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    have = []
    for nm, lab, col in plants:
        f = glob.glob(os.path.join(GTY, f"{nm}_weld", f"joint_excite_{joint}_*.npz"))
        if f:
            have.append((nm, lab, col, f[0]))
    if not have:
        return None, f"no sim recording of {joint} in {GTY}/<plant>_weld/ for {[p[0] for p in plants]}"
    rec = os.path.join(recs, os.path.basename(have[0][3]))
    if not os.path.exists(rec):
        return None, f"no robot recording {rec}"
    meta, c, ts, q = load_rec(rec)
    tc, tgt, seg = c[:, 0], c[:, 1], c[:, 3].astype(int)
    t0, cen = tc[0], meta["centre"]
    fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI)
    nj = nice_joint(joint)
    fig.text(0.03, 0.955, f"Hanging-robot check, {nj}: the robot vs the plants", fontsize=24, weight="semibold", va="center")
    fig.text(0.03, 0.912, "The robot hung on the gantry (2026-12-07) and moved one joint alone with recorded 50 Hz commands; each plant "
             "replays the same commands, its torso held in place.\nThe joint shown is the one whose check (panel C) improved most "
             "from the start plant to the best plant.", fontsize=12.5, color=INK2, va="center", linespacing=1.5)
    wins = []
    if (seg == 1).any():
        wins.append((tc[seg == 1][0] - t0 - 0.3, tc[seg == 1][-1] - t0 + 0.3,
                     f"Step test: the command steps {meta['step'] * 1e3:.0f} mrad, holds 3 s, steps back"))
    if (seg == 4).any():
        c0 = tc[seg == 4][0] - t0
        f15 = meta["f0"] * (meta["f1"] / meta["f0"]) ** (15.0 / meta["chirp_s"])
        wins.append((c0, c0 + 15.0, f"Slow chirp, its first 15 s ({meta['f0']:.1f} → {f15:.1f} Hz)"))
    axs = []
    for i, (a0, a1, ttl) in enumerate(wins):
        ax = fig.add_axes([0.06 + i * 0.475, 0.33, 0.43, 0.47])
        hgrid(ax)
        ax.set_xlim(a0, a1)
        ax.set_xlabel("time from the test's start (s)")
        if i == 0:
            ax.set_ylabel("joint angle about the test centre (mrad)")
        ax.set_title(ttl, loc="left", fontsize=13, pad=8)
        ax.step(tc - t0, (tgt - cen) * 1e3, where="post", color=AXIS, lw=1.4, ls=(0, (4, 2)), zorder=1)
        ax.plot(ts - t0, (q - cen) * 1e3, color=INK, lw=2.2, zorder=4)
        for nm, lab, col, f in have:
            _, _, tss, qq = load_rec(f)
            ax.plot(tss - t0, (qq - cen) * 1e3, color=col, lw=2.0, zorder=3)
        axs.append(ax)
    ys = [ax.get_ylim() for ax in axs]
    for ax in axs:
        ax.set_ylim(min(y[0] for y in ys), max(y[1] for y in ys))
    hands = [Line2D([], [], color=INK, lw=2.2, label="robot"), Line2D([], [], color=AXIS, lw=1.4, ls=(0, (4, 2)), label="command")]
    hands += [Line2D([], [], color=col, lw=2.0, label=lab) for _, lab, col, _ in have]
    fig.legend(handles=hands, ncol=len(hands), loc="lower left", bbox_to_anchor=(0.055, 0.82), frameon=False, fontsize=12)
    # the joint's numbers, robot vs each plant (gantry_replay's analysis, from <plant>_weld.json when it exists): the quantities the
    # fit scores on this joint (its JG entries) + the torque delay (one entry for all joints together)
    scored = {k.split("|")[1] for k in best["gantry"] if k.startswith(joint + "|")} | {"delay"}
    cols = [c for c in [("fric", "friction (Nm)", "{:.2f}"), ("stick", "stick band (mrad)", "{:.1f}"), ("g0", "low-freq gain", "{:.3f}"),
                        ("fn", "natural freq (Hz)", "{:.2f}"), ("zeta", "damping ratio", "{:.3f}"), ("delay", "torque delay (ms)", "{:.1f}")]
            if c[0] in scored]
    rows = []
    for nm, lab, col, _ in have:
        wj = os.path.join(GTY, f"{nm}_weld.json")
        if os.path.exists(wj):
            v = json.load(open(wj))["joints"].get(joint)
            if v:
                if not rows:
                    rows.append(("robot", INK, v["robot"]))
                rows.append((lab, col, v["sim"]))
    y = 0.205
    fig.text(0.06, y + 0.035, f"{nj}: the numbers the fit scores, as gantry_replay reads each recording", fontsize=12.5,
             weight="semibold", va="bottom")
    xs = [0.33 + i * 0.12 for i in range(len(cols))]
    for xx, (_, h, _) in zip(xs, cols):
        fig.text(xx, y, h, fontsize=11, color=INK2, ha="right", va="center")
    for r, (lab, col, d) in enumerate(rows):
        yy = y - 0.035 * (r + 1)
        fig.add_artist(Line2D([0.06, 0.075], [yy, yy], color=col, lw=3, transform=fig.transFigure))
        fig.text(0.082, yy, lab, fontsize=11.5, va="center")
        for xx, (k, _, fm) in zip(xs, cols):
            fig.text(xx, yy, "–" if d.get(k) is None else fm.format(d[k]), fontsize=11.5, ha="right", va="center")
    missing = [lab for nm, lab, col in plants if nm not in [h[0] for h in have]]
    note = (f"Not yet replayed on the gantry: {', '.join(missing)}." if missing else "")
    fig.text(0.03, 0.012, (note + "  " if note else "") + f"Robot recording {os.path.basename(rec)};  sim recordings logs/gantry_replay/"
             f"<plant>_weld/ (tools/gantry_replay.py, torso welded).", fontsize=9.5, color=INK2, va="bottom")
    fig.canvas.draw()
    out = np.asarray(fig.canvas.buffer_rgba()).copy()
    plt.close(fig)
    return out, note


# ── main ──────────────────────────────────────────────────────────────────────────────────────────────────────────────────────
def main():
    ap = argparse.ArgumentParser(description="a ~30 s MP4 of a plant fit's convergence, from a COPY of its Optuna SQLite file")
    ap.add_argument("--db", required=True, help="a COPY of logs/plant_fit_cl/study_<tag>.db (sqlite3 <db> \".backup <copy>\")")
    ap.add_argument("--tag", default="g2", help="the search's tag (title, best_<tag>.json, the live file guard)")
    ap.add_argument("--out", default=os.path.join(FIT, "video", "g2_fit.mp4"))
    ap.add_argument("--seconds", type=float, default=30.0, help="total length: animation + hold + end card")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--hold", type=float, default=3.0, help="s the final frame is held")
    ap.add_argument("--endcard", type=float, default=5.0, help="s of the hanging-robot end card (0 = none)")
    ap.add_argument("--params", default="gain_knee,gain_ankle,gain_hip,damp_scale,fimp_ankle,delay_ms", help="panel B, up to 6")
    ap.add_argument("--ymax", type=float, default=6.0, help="panel A's top; higher objectives are drawn as triangles at the edge")
    ap.add_argument("--ref-eval", default=os.path.join(FIT, "eval_g1e0.json"), help="n3best's eval on the same six runs (per-run J)")
    ap.add_argument("--ref-gantry", default=os.path.join(GTY, "n3best_weld.json"), help="n3best's hanging table (its JG)")
    ap.add_argument("--trace-joint", default="auto", help="end card joint (auto = the one whose check improved most), e.g. L_knee")
    ap.add_argument("--trace-plants", default="base_g2,best_g2", help="logs/gantry_replay/<name>_weld dirs on the end card, in order")
    ap.add_argument("--recs", default=RECS, help="the robot's gantry recordings")
    ap.add_argument("--frame", type=int, default=None, help="write ONE frame (the state after this trial number) to --png, no video")
    ap.add_argument("--card", action="store_true", help="write ONLY the end card to --png, no video")
    ap.add_argument("--png", default="", help="the PNG of --frame / --card (a video run always writes <out>_final.png, <out>_endcard.png)")
    a = ap.parse_args()

    if os.nice(0) < 19:                                  # the plant search and the s8 exams come first
        os.nice(19 - os.nice(0))
    live = os.path.realpath(os.path.join(FIT, f"study_{a.tag}.db"))
    if os.path.realpath(a.db) == live:
        sys.exit(f"{a.db} is the LIVE study file: make a copy first:  sqlite3 {live} \".backup {os.path.join(FIT, 'video', 'study_' + a.tag + '_copy.db')}\"")
    T, other, bounds = load_study(a.db)
    if not T:
        sys.exit("no completed trial in " + a.db)
    bad = [t["n"] for t in T if t["missing"]]
    print(f"{len(T)} completed trials (t{T[0]['n']} .. t{T[-1]['n']}); not completed: {other or 'none'}; missing attrs: {bad or 'none'}")
    T = [t for t in T if not t["missing"]]
    ref = load_reference(a.ref_eval, a.ref_gantry)
    params = [p for p in a.params.split(",") if p][:6]
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    style(plt)
    board = Board(T, bounds, ref, params, a.tag, a.ymax)
    best = T[board.inc[-1]]
    bj = os.path.join(FIT, f"best_{a.tag}.json")
    if os.path.exists(bj):
        bt = json.load(open(bj)).get("trial")
        print(f"best in the copy: t{best['n']} obj {best['obj']:.4f};  {bj}: t{bt}" + ("" if bt == best["n"] else
              "  <-- DIFFERENT: the end card's 'final best' replay is of best_*.json's trial"))
    wj = os.path.join(GTY, f"best_{a.tag}_weld.json")
    if os.path.exists(wj):                               # the morning's gantry_replay of best_<tag>.json must give that trial's JG back
        jg = gantry_score(json.load(open(wj))["joints"])[0]
        print(f"{wj}: JG {jg:.4f} vs t{best['n']} in the copy JG {best['JG']:.4f}" + ("" if abs(jg - best["JG"]) < 1e-3 else
              "  <-- DIFFERENT: the end card's 'final best' trace is not the best trial's plant"))

    if a.frame is not None:
        k = sum(1 for t in T if t["n"] <= a.frame)
        board.frame(max(k, 1))
        png = a.png or os.path.join(FIT, "video", f"{a.tag}_frame_t{a.frame}.png")
        os.makedirs(os.path.dirname(os.path.abspath(png)), exist_ok=True)
        board.fig.savefig(png, dpi=DPI)
        print("wrote", png)
        return

    # the end card first (one image), so that a missing input is said before the long part
    card, note = None, ""
    if a.endcard > 0:
        joint = a.trace_joint
        if joint == "auto":
            joint, drop = pick_joint(T, best)
            print("end card joint (auto): " + ", ".join(f"{j} {d:+.2f}" for j, d in sorted(drop.items(), key=lambda kv: -kv[1])[:4]))
        lab = {f"base_{a.tag}": ("start plant (trial 0)", START), f"best_{a.tag}": (f"final best (trial {best['n']})", C1),
               "n3best": ("n3best (today's exam plant)", C3)}
        extra = iter([C3, C2])
        plants = [(nm, *lab.get(nm, (nm, None))) for nm in a.trace_plants.split(",") if nm]
        plants = [(nm, l_, c_ or next(extra, INK2)) for nm, l_, c_ in plants]
        card, note = endcard(joint, plants, T, best, a.tag, a.recs)
        print("end card:", "none -- " + note if card is None else (note or "all plants present"))
    if a.card:
        if card is None:
            sys.exit("no end card (see above)")
        png = a.png or os.path.join(FIT, "video", f"{a.tag}_endcard.png")
        import matplotlib.image as mpimg
        mpimg.imsave(png, card)
        print("wrote", png)
        return

    fps = a.fps
    n_hold, n_card = int(round(a.hold * fps)), (int(round(a.endcard * fps)) if card is not None else 0)
    n_anim = max(int(round(a.seconds * fps)) - n_hold - n_card, 2)
    # frame f shows the first k_f trials, k_f rising linearly from 1 to all; one render per distinct k, repeated when trials < frames
    kf = np.clip(np.round(1 + np.arange(n_anim) / (n_anim - 1) * (len(T) - 1)).astype(int), 1, len(T))
    ks, reps = np.unique(kf, return_counts=True)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgba", "-s", f"{W}x{H}", "-r", str(fps),
                           "-i", "-", "-c:v", "libx264", "-preset", "medium", "-crf", "18", "-pix_fmt", "yuv420p", "-threads", "2",
                           "-movflags", "+faststart", a.out], stdin=subprocess.PIPE)
    nfr = 0
    last = None
    for i, (k, r) in enumerate(zip(ks, reps)):
        board.frame(int(k))
        last = board.rgba()
        assert last.shape[:2] == (H, W), last.shape
        for _ in range(int(r)):
            ff.stdin.write(last.tobytes())
            nfr += 1
        if i % 100 == 0:
            print(f"  frame {nfr}/{n_anim}: trial {T[k - 1]['n']}", flush=True)
    for _ in range(n_hold):
        ff.stdin.write(last.tobytes())
        nfr += 1
    if card is not None:                                 # a dip to white (no double exposure): 6 frames out, 6 frames in
        nf = min(6, n_card // 6)
        white = np.full_like(card, 255)
        for i in range(n_card):
            if i < nf:
                w = (i + 1) / (nf + 1)
                fr = (last.astype(np.float32) * (1 - w) + white * w).astype(np.uint8)
            elif i < 2 * nf:
                w = (i - nf + 1) / (nf + 1)
                fr = (white.astype(np.float32) * (1 - w) + card.astype(np.float32) * w).astype(np.uint8)
            else:
                fr = card
            ff.stdin.write(fr.tobytes())
            nfr += 1
    ff.stdin.close()
    rc = ff.wait()
    if rc:
        sys.exit(f"ffmpeg failed ({rc})")
    base = os.path.splitext(a.out)[0]
    import matplotlib.image as mpimg
    mpimg.imsave(base + "_final.png", last)
    if card is not None:
        mpimg.imsave(base + "_endcard.png", card)
    print(f"wrote {a.out}: {nfr} frames = {nfr / fps:.1f} s ({len(T)} trials over {n_anim} frames, hold {n_hold}, end card {n_card}); "
          f"stills {base}_final.png" + (f", {base}_endcard.png" if card is not None else ""))


if __name__ == "__main__":
    main()
