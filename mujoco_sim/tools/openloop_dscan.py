#!/usr/bin/env python3
"""openloop_dscan.py <bag dir> [--d -0.12:0.04:0.01] [--extra -0.061,-0.059] [-j 7] -- scan ONE plant parameter with the open-loop sim
(tools/replay_openloop.py --mode joints): the ankle-pitch left-right encoder offset difference d on top of the bag's (table-C corrected)
angles, true = reported - offset with o_L = +d/2, o_R = -d/2 (P6 of tools/enc_patterns.py is d = -0.061). Question: is the open-loop
divergence SMOOTH in d with a clear minimum (the closed-loop whole-run rmse was chaotic: +-1 mrad moved it by 4 %)?
Objectives per d (from each run's windows.csv; divergence = sim - robot, IMU-equivalent, deg):
  all     the median over all windows of |d_roll| + |d_pitch| at 1 s after the re-sync (robust to the falls)
  quiet   the mean of the same over the QUIET stands: stand command and the robot's feet both down (no sole point > 10 mm up, d = 0
          kinematics) for the whole window -- a static plant check: the attitude the sim body settles to on the robot's joints
  bias    the quiet stands' mean SIGNED roll and pitch divergence at 1 s
Runs missing d values in parallel (-j), then writes logs/replay/openloop/dscan/dscan.csv + dscan.png and prints the table.
"""
import argparse
import csv
import glob
import json
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
OUTD = os.path.join(HERE, "..", "logs", "replay", "openloop", "dscan")


def quiet_windows(bag, window=2.0, t1=None):
    import replay_robot as rr
    R = rr.load_robot(bag)
    kin = rr.Kin()
    t, Q, _ = rr.robot_state(R, "legodo", kin=kin)
    zf = np.array([[f[0] for f in kin.feet(q[3:7], q[7:])] for q in Q]) + Q[:, 2:3]
    up = zf.max(1) > 0.010
    t1 = t1 or float(R["plan"]["duration"])
    out = []
    for s in np.arange(0.0, t1 - 1e-9, window):
        m = (t >= s) & (t < s + window)
        out.append(bool(m.any() and not up[m].any()))
    return out


def objectives(d_dir, quiet):
    W = list(csv.DictReader(open(os.path.join(d_dir, "windows.csv"))))
    g = lambda r, k: float(r[k])
    a1 = np.array([abs(g(r, "d1_roll")) + abs(g(r, "d1_pitch")) for r in W])
    Q = [r for r in W if int(r["k"]) < len(quiet) and quiet[int(r["k"])] and r["phase"] == "stand"]
    q1 = np.array([abs(g(r, "d1_roll")) + abs(g(r, "d1_pitch")) for r in Q])
    return {"all_median_1s": float(np.nanmedian(a1)), "quiet_mean_1s": float(np.nanmean(q1)),
            "quiet_roll_1s": float(np.nanmean([g(r, "d1_roll") for r in Q])), "quiet_pitch_1s": float(np.nanmean([g(r, "d1_pitch") for r in Q])),
            "quiet_n": len(Q), "falls": sum(1 for r in W if r["t_fall"] != "nan"), "windows": len(W)}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("bag")
    ap.add_argument("--d", default="-0.12:0.04:0.01", help="lo:hi:step (rad)")
    ap.add_argument("--extra", default="", help="more d values, comma separated (the +-1 mrad smoothness probes)")
    ap.add_argument("-j", type=int, default=7)
    ap.add_argument("--out", default="dscan", help="output dir under logs/replay/openloop (default dscan; another name re-runs the scan "
                    "elsewhere, e.g. to check that it reproduces)")
    a = ap.parse_args()
    global OUTD
    OUTD = os.path.join(HERE, "..", "logs", "replay", "openloop", a.out)
    lo, hi, st = (float(x) for x in a.d.split(":"))
    ds = sorted({round(x, 4) for x in np.arange(lo, hi + st / 2, st)} | {round(float(x), 4) for x in a.extra.split(",") if x})
    os.makedirs(OUTD, exist_ok=True)
    py = sys.executable

    def run(d):
        tag = f"{a.out}/d{d:+.3f}"
        if os.path.exists(os.path.join(OUTD, f"d{d:+.3f}", "windows.csv")):
            return d
        with open(os.path.join(OUTD, f"log_{d:+.3f}.txt"), "w") as f:
            subprocess.run([py, os.path.join(HERE, "replay_openloop.py"), a.bag, "--d", f"{d:.4f}", "--tag", tag], stdout=f, stderr=f, check=True)
        return d
    with ThreadPoolExecutor(a.j) as ex:
        list(ex.map(run, ds))
    qf = os.path.join(OUTD, "quiet.json")
    quiet = json.load(open(qf)) if os.path.exists(qf) else quiet_windows(a.bag)
    json.dump(quiet, open(qf, "w"))
    rows = [{"d": d, **objectives(os.path.join(OUTD, f"d{d:+.3f}"), quiet)} for d in ds]
    with open(os.path.join(OUTD, "dscan.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        for r in rows:
            w.writerow({k: (f"{v:.4f}" if isinstance(v, float) else v) for k, v in r.items()})
    print(f"| d (rad) | all windows: median abs div at 1 s | quiet stands (n {rows[0]['quiet_n']}): mean abs div at 1 s | quiet: mean roll / pitch "
          f"at 1 s | falls / {rows[0]['windows']} |")
    print("|---|---|---|---|---|")
    for r in rows:
        print(f"| {r['d']:+.3f} | {r['all_median_1s']:.2f} | {r['quiet_mean_1s']:.2f} | {r['quiet_roll_1s']:+.2f} / {r['quiet_pitch_1s']:+.2f} | "
              f"{r['falls']} |")
    plot(rows, os.path.join(OUTD, "dscan.png"))
    print(f"[dscan] {os.path.normpath(os.path.join(OUTD, 'dscan.csv'))}, dscan.png")
    return 0


def plot(rows, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import replay_figure as rf
    d = np.array([r["d"] for r in rows])
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 7.2), sharex=True, dpi=150, facecolor=rf.SURFACE)
    for ax in (ax1, ax2):
        ax.set_facecolor(rf.SURFACE)
        ax.grid(True, axis="y", color=rf.GRID, lw=0.6)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        for s in ("left", "bottom"):
            ax.spines[s].set_color(rf.MUTED)
        ax.tick_params(colors=rf.INK2, labelsize=10)
        for x, lab in ((0.0, "bag as recorded"), (-0.061, "P6")):
            ax.axvline(x, color=rf.MUTED, lw=0.9, ls="--", zorder=1)
    ax1.text(0.0, 1.0, " bag as recorded", transform=ax1.get_xaxis_transform(), color=rf.INK2, fontsize=9, va="top")
    ax1.text(-0.061, 1.0, " P6 (d -0.061)", transform=ax1.get_xaxis_transform(), color=rf.INK2, fontsize=9, va="top")
    ax1.plot(d, [r["all_median_1s"] for r in rows], color=rf.SERIES[0], lw=2, marker="o", ms=3.5, label="all windows: median")
    ax1.plot(d, [r["quiet_mean_1s"] for r in rows], color=rf.SERIES[1], lw=2, marker="o", ms=3.5, label="quiet stands: mean")
    ax1.set_ylabel("|roll| + |pitch| divergence\nat 1 s [deg]", color=rf.INK2, fontsize=10)
    ax1.legend(frameon=False, fontsize=10, loc="upper left", bbox_to_anchor=(0.0, 0.93))
    ax2.axhline(0.0, color=rf.MUTED, lw=0.8)
    ax2.plot(d, [r["quiet_roll_1s"] for r in rows], color=rf.SERIES[2], lw=2, marker="o", ms=3.5, label="roll (+ = right side down)")
    ax2.plot(d, [r["quiet_pitch_1s"] for r in rows], color=rf.INK, lw=2, marker="o", ms=3.5, label="pitch (+ = forward)")
    ax2.set_ylabel("quiet stands: mean signed\ndivergence at 1 s [deg]", color=rf.INK2, fontsize=10)
    ax2.set_xlabel("d = o_L - o_R, ankle-pitch encoder offset difference on top of the bag [rad]   (true = reported - offset)",
                   color=rf.INK2, fontsize=10)
    ax2.legend(frameon=False, fontsize=10, loc="lower right")
    fig.suptitle("Open-loop divergence vs the ankle-pitch L-R offset d (sim - robot, 2 s windows)",
                 x=0.07, ha="left", fontsize=12, color=rf.INK, fontweight="bold")
    fig.subplots_adjust(left=0.13, right=0.98, top=0.92, bottom=0.1, hspace=0.12)
    fig.savefig(path, facecolor=rf.SURFACE)


if __name__ == "__main__":
    sys.exit(main())
