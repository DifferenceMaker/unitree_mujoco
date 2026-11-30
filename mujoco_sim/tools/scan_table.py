#!/usr/bin/env python3
"""scan_table.py <scan json> [...] -- a plant_fit_cl.py scan (or eval) record as one line per variant (2026-11-30 night): J, J2, the
J2 groups that the structure scans aim at (stops, rock, straight, drift, gait), falls, and the read-outs against the robot: steps after
a stop (median of the per-run medians / the largest), roll swing after a stop (deg), foot lift p90 (cm), step rate (/s)."""
import json
import sys

import numpy as np

for f in sys.argv[1:]:
    J = json.load(open(f))
    V = J.items() if "runs" not in J else [(J.get("tag", f), J)]
    print(f"{'variant':10s} {'J':>6s} {'J2':>6s} | {'stops':>5s} {'rock':>5s} {'strt':>5s} {'drift':>5s} {'gait':>5s} | falls | steps sim/robot     rock sim/rob  lift sim/rob  rate sim/rob")
    for nm, v in V:
        R = v["runs"]
        p2 = lambda g: np.mean([o.get("parts2", {}).get(g, 16.0) for o in R.values()])
        st = [o.get("steps_sim") for o in R.values() if o.get("steps_sim")]
        sr = [o.get("steps_robot") for o in R.values() if o.get("steps_robot")]
        m = lambda q, w: np.mean([o.get(f"{q}_{w}") or np.nan for o in R.values()])
        falls = sum(o.get("sim_fall") is not None for o in R.values())
        print(f"{nm:10s} {v['J']:6.3f} {v.get('J2') or np.nan:6.3f} | {p2('stops'):5.2f} {p2('rock'):5.2f} {p2('straight'):5.2f} {p2('drift'):5.2f} {p2('gait'):5.2f} | {falls:5d} | "
              f"{np.mean([s[0] for s in st]):4.1f}/{max(s[1] for s in st):3.0f} vs {np.mean([s[0] for s in sr]):4.1f}/{max(s[1] for s in sr):3.0f}   "
              f"{m('rock', 'sim'):4.2f}/{m('rock', 'robot'):4.2f}   {m('lift', 'sim'):4.2f}/{m('lift', 'robot'):4.2f}   {m('rate', 'sim'):4.2f}/{m('rate', 'robot'):4.2f}")
