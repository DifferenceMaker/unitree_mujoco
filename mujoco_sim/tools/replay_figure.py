#!/usr/bin/env python3
"""replay_figure.py label=<replay dir> [label=<dir> ...] --out fig.png [--t0 S --t1 S] -- ROLL and PITCH vs time of one robot run: the
robot's 1 Hz LEAN samples (the reference) against each sim replay of the same command timeline, the command phases shaded
(real2sim, 2026-11-24).

Same time base and baselines as tools/replay_gap.py (via tools/replay_align.py): t = 0 at the policy switch, each side relative to its
own balance stand. Each sim is drawn as its 1 s trailing mean (what replay_gap.py pairs with a robot sample) over its raw 10 Hz trace
(faint); the legend carries replay_gap.py's own whole-run and walking rmse, so the figure and the gap table agree.

  python3 tools/replay_figure.py "sim, perfect encoders=logs/replay/vid_lm7s_enc02_zero" "sim, ankle gap P6=logs/replay/vid_lm7s_enc02_P6" \
      --out logs/replay/video/lm7s_enc02_lean.png
draw_lean() is also the chart of tools/replay_video.py.
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import replay_align as ra  # noqa: E402

# the dataviz reference palette, light mode: categorical slots 1-3 (validated all-pairs), ink, recessive chrome
SERIES = ["#2a78d6", "#eb6834", "#1baf7a"]
INK, INK2, MUTED, GRID, SURFACE, SHADE = "#0b0b0b", "#52514e", "#8a8984", "#e4e3df", "#fcfcfb", "#ecebe7"
ROBOT = INK
PH_LABEL = {"fwd": "fwd", "back": "back", "left": "left", "right": "right", "turnL": "turn L", "turnR": "turn R"}


def parse_pairs(pairs):
    out = []
    for p in pairs:
        if "=" not in p:
            sys.exit(f"expected label=dir, got {p!r}")
        lab, d = p.rsplit("=", 1)
        out.append((lab, d))
    return out


MIN_BLOCK_S = 1.0   # a command block shorter than this (a 0.1 s first click of a ramp) is neither shaded nor labelled


def ylims(reps, t0, t1, key, robot=None):
    """a common y range for one axis over the window: every sim's 1 s mean (the raw 10 Hz may clip) + the robot's samples between their
    1.5th and 98.5th percentile (a lone spike would squash the rest; draw_lean marks off-scale samples at the edge), padded,
    always holding 0 and >= 3 deg tall. robot = the bag's full-rate series: its 1 s mean + its raw trace between the 3rd and 97th
    percentile (the gait's own swing at 470 Hz would otherwise set the scale)"""
    v = []
    if robot is not None:
        m = (robot["t"] >= t0) & (robot["t"] <= t1)
        if m.any():
            v.append(robot[key + "1"][m])
            rv = robot[key][m]
            v.append(np.array([np.percentile(rv, 3), np.percentile(rv, 97)]))
    else:
        r = reps[0]
        m = (r["rob_t"] >= t0) & (r["rob_t"] <= t1)
        rv = r["rob_" + key][m]
        if len(rv):
            v.append(np.clip(rv, np.percentile(rv, 1.5), np.percentile(rv, 98.5)))
    for r in reps:
        m = (r["sim_t"] >= t0) & (r["sim_t"] <= t1)
        v.append(r["sim_" + key + "1"][m])
    v = np.concatenate(v)
    lo, hi = min(0.0, float(v.min())), max(0.0, float(v.max()))
    pad = 0.06 * (hi - lo) + 0.15
    lo, hi = lo - pad, hi + pad
    if hi - lo < 3.0:
        c = 0.5 * (hi + lo); lo, hi = c - 1.5, c + 1.5
    return lo, hi


ROBOT_BAG_LABEL = "robot (measured: bag IMU, thin = 470 Hz, bold = 1 s mean)"


def draw_lean(ax_roll, ax_pitch, reps, labels, t0, t1, fs=11, raw=True, phase_labels=True, legend_extra=None, robot=None, blocks=None,
              robot_label=ROBOT_BAG_LABEL, overlays=None, marks=None):
    """the two strips: phases shaded, the robot (black: its 1 Hz LEAN samples as dots on a thin line, or with robot = a bag series
    (tools/replay_robot.py load_robot: t, roll, pitch, roll1, pitch1) its full-rate trace thin + its 1 s trailing mean bold), each sim's
    1 s mean (+ faint raw 10 Hz). blocks = the command blocks (default: the first replay's).
    overlays = more series drawn as they are (no mean): [{t, roll, pitch, color, label, lw}] (the open-loop sim: NaN-broken at its
    re-syncs); marks = {times, color}: a faint vertical line per time when <= 40 fall in the window, else a short tick at the strip's foot"""
    blocks = blocks if blocks is not None else reps[0]["blocks"]
    for ax, key, name in ((ax_roll, "roll", "roll [deg]\n+ = right side down"), (ax_pitch, "pitch", "pitch [deg]\n+ = forward")):
        ax.set_facecolor(SURFACE)
        for p, b0, b1, pk in blocks:
            if p == "stand" or b1 < t0 or b0 > t1 or b1 - b0 < MIN_BLOCK_S:
                continue
            ax.axvspan(max(b0, t0), min(b1, t1), color=SHADE, lw=0, zorder=0)
        ax.axhline(0.0, color=MUTED, lw=0.8, zorder=1)
        ax.grid(True, axis="y", color=GRID, lw=0.6, zorder=0)
        for i, r in enumerate(reps):
            c = SERIES[i % len(SERIES)]
            m = (r["sim_t"] >= t0 - 1) & (r["sim_t"] <= t1 + 1)
            if raw:
                ax.plot(r["sim_t"][m], r["sim_" + key][m], color=c, lw=0.7, alpha=0.28, zorder=2)
            ax.plot(r["sim_t"][m], r["sim_" + key + "1"][m], color=c, lw=2.0, zorder=3,
                    label=labels[i] + ((legend_extra[i]) if legend_extra else ""))
        for o in overlays or []:
            m = (o["t"] >= t0 - 1) & (o["t"] <= t1 + 1)
            ax.plot(o["t"][m], o[key][m], color=o["color"], lw=o.get("lw", 1.2), zorder=3.5, label=o["label"])
        if marks is not None:
            mt = np.asarray(marks["times"]); mt = mt[(mt >= t0) & (mt <= t1)]
            if len(mt) <= 40:
                for x in mt:
                    ax.axvline(x, color=marks["color"], lw=0.8, alpha=0.35, zorder=1.5)
            else:
                ax.plot(np.repeat(mt, 3), np.tile([0.0, 0.045, np.nan], len(mt)), color=marks["color"], lw=0.9, alpha=0.7,
                        transform=ax.get_xaxis_transform(), zorder=6, clip_on=False)
        ax.set_xlim(t0, t1)
        lo, hi = ylims(reps, t0, t1, key, robot)
        ax.set_ylim(lo, hi)
        if robot is not None:
            m = (robot["t"] >= t0 - 1) & (robot["t"] <= t1 + 1)
            ax.plot(robot["t"][m], robot[key][m], color=ROBOT, lw=0.45, alpha=0.30, zorder=4)
            ax.plot(robot["t"][m], robot[key + "1"][m], color=ROBOT, lw=2.0, zorder=5, label=robot_label)
        else:
            r = reps[0]
            m = (r["rob_t"] >= t0 - 1) & (r["rob_t"] <= t1 + 1)
            ax.plot(r["rob_t"][m], r["rob_" + key][m], color=ROBOT, lw=1.0, alpha=0.55, zorder=4)
            ax.plot(r["rob_t"][m], r["rob_" + key][m], ls="none", marker="o", ms=3.6, mfc=ROBOT, mec=SURFACE, mew=0.6, zorder=5,
                    label="robot (measured, 1 Hz IMU samples)")
            rt, rv = r["rob_t"][m], r["rob_" + key][m]
            for sel, y, mk in ((rv > hi, hi, "^"), (rv < lo, lo, "v")):      # off-scale robot samples: a triangle on the edge
                if sel.any():
                    ax.plot(rt[sel], np.full(sel.sum(), y), ls="none", marker=mk, ms=6, mfc=ROBOT, mec=SURFACE, mew=0.6, zorder=6,
                            clip_on=False)
        ax.set_ylabel(name, fontsize=fs, color=INK2)
        ax.tick_params(labelsize=fs - 1, colors=INK2, length=3)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        for s in ("left", "bottom"):
            ax.spines[s].set_color(MUTED); ax.spines[s].set_linewidth(0.8)
    if phase_labels:   # above the roll strip's frame (x in data, y in axes units), never over a trace
        tr = ax_roll.get_xaxis_transform()
        rend = ax_roll.figure.canvas.get_renderer()
        last = None                             # the right edge (px) of the last label drawn
        for p, b0, b1, pk in blocks:
            if p == "stand" or b1 < t0 or b0 > t1 or b1 - b0 < MIN_BLOCK_S:
                continue
            v = abs(pk[2]) if p.startswith("turn") else abs(pk[0] if p in ("fwd", "back") else pk[1])
            unit = "rad/s" if p.startswith("turn") else "m/s"
            wz = f", wz {pk[2]:+.2f}" if pk[2] and not p.startswith("turn") else ""
            # the full label, then shorter ones when it would overlap its left neighbour, else none (the shading still shows it)
            for txt in (f"{PH_LABEL[p]} {v:.2f} {unit}{wz}", f"{PH_LABEL[p]} {v:.2f}" + ("+wz" if wz else ""), PH_LABEL[p]):
                h = ax_roll.text(0.5 * (max(b0, t0) + min(b1, t1)), 1.035, txt, ha="center", va="bottom",
                                 fontsize=fs - 2, color=INK2, zorder=6, transform=tr)
                bb = h.get_window_extent(rend)
                if last is None or bb.x0 > last + 6:
                    last = bb.x1
                    break
                h.remove()
    ax_pitch.set_xlabel("time since the policy switch [s]", fontsize=fs, color=INK2)
    return ax_roll.get_legend_handles_labels()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("pairs", nargs="+", help="label=<logs/replay/<tag>> (replays of the SAME robot run; the first one's plan is the reference)")
    ap.add_argument("--out", required=True)
    ap.add_argument("--t0", type=float, default=None)
    ap.add_argument("--t1", type=float, default=None)
    ap.add_argument("--no-raw", action="store_true", help="only the 1 s means of the sims")
    ap.add_argument("--title", default="")
    ap.add_argument("--bag", default="", help="the run's robot bag dir: draw the robot from it at full rate (tools/replay_robot.py) "
                                              "instead of the 1 Hz LEAN samples")
    ap.add_argument("--ol", default="", help="an open-loop run (tools/replay_openloop.py output dir): its raw trace + re-sync ticks")
    a = ap.parse_args()
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    pairs = parse_pairs(a.pairs)
    reps = [ra.load_replay(d) for _, d in pairs]
    labels = [l for l, _ in pairs]
    runs = {os.path.dirname(r["plan"]["log"]) for r in reps}
    if len(runs) > 1:
        sys.exit(f"the replays are of different robot runs: {sorted(runs)}")
    t0 = a.t0 if a.t0 is not None else 0.0
    t1 = a.t1 if a.t1 is not None else min(float(r["sim_t"][-1]) for r in reps)
    G = ra.gap_stats([d for _, d in pairs])
    extra = []
    for g in G:
        al, mv = g["all"]["roll"], g["moving"]["roll"]
        extra.append(f"  (roll rmse vs robot: whole run {al['rmse']:.2f}, walking {mv['rmse']:.2f} deg)" if al and mv else "")
    robot = None
    if a.bag:
        import replay_robot as rr
        R = rr.load_robot(a.bag, plan=reps[0]["plan"])
        robot = {k[4:]: v for k, v in R.items() if k.startswith("rob_")}
    overlays, marks = None, None
    if a.ol:
        import json as _json
        z = np.load(os.path.join(a.ol, "state.npz")); meta = _json.loads(str(z["meta"]))
        S, T = z["S"], z["t"]
        base = reps[0]["rob_bal"]
        brk = np.nonzero(np.diff(S[:, 4]) != 0)[0] + 1
        ins = lambda v: np.insert(v.astype(float), brk, np.nan)
        overlays = [{"t": ins(T), "roll": ins(S[:, 0] - base[0]), "pitch": ins(S[:, 1] - base[1]), "color": SERIES[len(reps) % len(SERIES)],
                     "lw": 1.1, "label": f"sim, open loop ({meta['mode']}, re-synced every {meta['window']:g} s: ticks)"}]
        marks = {"times": z["syncs"], "color": SERIES[len(reps) % len(SERIES)]}
    fig, (axr, axp) = plt.subplots(2, 1, figsize=(16, 8.2), sharex=True, dpi=150, facecolor=SURFACE)
    h, l = draw_lean(axr, axp, reps, labels, t0, t1, fs=11, raw=not a.no_raw, legend_extra=extra, robot=robot, overlays=overlays,
                     marks=marks)
    run = os.path.basename(next(iter(runs)))
    title = a.title or f"{reps[0]['walk']}: robot run {run[:22]} vs its MuJoCo replays (closed loop, same commands)"
    fig.suptitle(title, x=0.06, ha="left", y=0.985, fontsize=14, color=INK, fontweight="bold")
    fig.text(0.06, 0.952, "Each trace relative to its own balance stand before the switch (robot roll %+.2f / pitch %+.2f deg; as tools/replay_gap.py).\n"
             "Sims: 1 s trailing mean, faint = raw 10 Hz.  Shaded = a walking command.  Triangle = a robot sample off the scale." % reps[0]["rob_bal"],
             fontsize=10, color=INK2, ha="left", va="top", linespacing=1.5)
    order = [len(h) - 1] + list(range(len(h) - 1))        # the robot first
    fig.legend([h[i] for i in order], [l[i] for i in order], loc="upper left", bbox_to_anchor=(0.06, 0.902), ncol=len(h),
               frameon=False, fontsize=10, handlelength=2.2, columnspacing=2.0, markerscale=1.6)
    fig.subplots_adjust(left=0.06, right=0.99, top=0.83, bottom=0.07, hspace=0.16)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    fig.savefig(a.out, facecolor=SURFACE)
    print(f"[figure] {a.out}  ({len(reps)} sims, t {t0:.1f} .. {t1:.1f} s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
