#!/usr/bin/env python3
"""replay_plan.py <MovementModule.log> [--out plan.json] [--tail-s 15] [--until HH:MM:SS.fff] [--switch-back S] -- a robot run as a rig
replay plan (real2sim phase 1, 2026-11-24).

A robot session's MovementModule tab log (~/robot_recordings/tabs_<stamp>_<policies>/MovementModule.log) holds everything a closed-loop
replay needs: the POLICY SWITCH line (balance -> walk), every user command with its wall time ("CMD / STOP vx .. vy .. wz .. (user)",
logged on change) and the robot's own lean at 1 Hz ("LEAN pitch .. roll ..": pitch + = forward, roll + = right side down).
This turns it into
  segments   the command timeline after the switch as the commander's script segments (name, vx, vy, wz, seconds), on the 20 ms policy
             grid, each boundary rounded from the ABSOLUTE time (no drift): "stand" = zero command, "c<k>" = the k-th non-zero command
  lean       the robot's LEAN samples under the walk policy as (t since the switch, pitch, roll), + the balance policy's mean before
             the switch (the IMU's own level reading: ~+1 deg of roll on this robot)
  spec       "name:vx:vy:wz:s,..." for the commander's `script` item (tools/replay_run.sh sends it)
The replay ends --tail-s after the last command (the log's end is the operator taking the robot back, not policy behaviour).
Worked: commands at 09:21:06.700 (vx 0.05) and 09:21:07.160 (vx 0.10) after a switch at 09:19:57.359 -> boundaries 69.34 s and 69.80 s
-> the vx 0.05 segment lasts 0.46 s.
--until HH:MM:SS.fff (2026-12-01): the plan ends there, every later command and LEAN line is ignored -- for a run where something
  outside the policy ended it (13:39:27.1 the BridgeModule tab was stopped with the robot in its harness; MovementModule kept printing a
  frozen state after it). Without it, the plan is unchanged.
--switch-back S (2026-12-01, the homing runs: the DecisionModule hands the robot back to the balance policy at the stop point): when the
  log has a second POLICY SWITCH (walk -> balance), the plan's commands end at that switch's REQUEST ("policy switch REQUESTED: <walk>
  -> <balance>"; the switch line when there is none) instead of at the switch, and the rig's spec continues with
      switch_bal:0:0:0:0,bal_after:0:0:0:S
  the commander's walk -> balance handover item (homing_commander.py, B5 since 2026-11-27): the rig requests the balance at the time the
  robot's MovementModule got the request, its own standing gate decides when it switches (the robot's: 0.32 s), and the balance stands
  S s. "segments" / "duration" (what the score blocks on and where it ends) stop at the request; "switch_back" records the robot's
  times. Without it a switch back still ends the replay at the switch (the default since 2026-11-24)."""
import argparse, json, os, re, sys

ap = argparse.ArgumentParser(); ap.add_argument("log"); ap.add_argument("--out", default=""); ap.add_argument("--tail-s", type=float, default=15.0)
ap.add_argument("--until", default="", help="HH:MM:SS.fff on the tab clock: the plan ends there (later commands / LEAN lines ignored)")
ap.add_argument("--switch-back", type=float, default=0.0, help="S > 0: replay the walk -> balance switch (its request time) + S s on the balance")
a = ap.parse_args()
T = re.compile(r"^(\d\d):(\d\d):(\d\d)\.(\d+) ")
CMD = re.compile(r"\] (CMD|STOP) vx ([+-][\d.]+) vy ([+-][\d.]+) wz ([+-][\d.]+) \(user\) \| sent wz ([+-][\d.]+) \| policy (\S+)")
LEAN = re.compile(r"\] LEAN pitch ([+-][\d.]+) deg \(\w+\)\s+roll ([+-][\d.]+) deg")
SW = re.compile(r"\] POLICY SWITCH: (\S+) -> (\S+) ")
REQ = re.compile(r"\] policy switch REQUESTED: (\S+) -> (\S+) ")


def sec(m):
    return int(m.group(1)) * 3600 + int(m.group(2)) * 60 + int(m.group(3)) + float("0." + m.group(4))


sw, cmds, lean, req = [], [], [], []
t_cut = sec(T.match(a.until + " ")) if a.until else None
for line in open(a.log, errors="replace"):
    m = T.match(line)
    if not m:
        continue
    t = sec(m)
    if t_cut is not None and t >= t_cut:
        break
    q = REQ.search(line)
    if q:
        req.append((t, q.group(1), q.group(2)))
    s = SW.search(line)
    if s:
        sw.append((t, s.group(1), s.group(2)))
    c = CMD.search(line)
    if c:
        cmds.append((t, float(c.group(2)), float(c.group(3)), float(c.group(4)), float(c.group(5)), c.group(6)))
    l = LEAN.search(line)
    if l:
        lean.append((t, float(l.group(1)), float(l.group(2))))
if not sw:
    sys.exit("no POLICY SWITCH line: the walk policy never engaged in this log")
t_sw, balance, walk = sw[0]
t_back = sw[1][0] if len(sw) > 1 else None   # a switch back to balance ends the replay
back = None
if a.switch_back > 0 and t_back is not None:   # --switch-back: the commands end at the switch-back REQUEST, the rig switches itself
    rq = [r for r in req if t_sw < r[0] <= t_back and r[1] == walk and r[2] == sw[1][2]]
    t_req = rq[-1][0] if rq else t_back
    back = {"t_request": round(t_req - t_sw, 3), "t_switch_robot": round(t_back - t_sw, 3), "gate_s": round(t_back - t_req, 3),
            "to": sw[1][2], "after_s": a.switch_back, "request_line": bool(rq)}
    t_back = t_req
after = [c for c in cmds if c[0] >= t_sw and (t_back is None or c[0] < t_back)]
if not after:
    sys.exit("no command after the switch")
t_end = min(after[-1][0] + a.tail_s, max(l[0] for l in lean) if lean else after[-1][0] + a.tail_s)
if t_back is not None:
    t_end = min(t_end, t_back)
if t_cut is not None:
    t_end = min(t_end, t_cut)
grid = lambda t: round(round((t - t_sw) / 0.02) * 0.02, 2)
bounds = [0.0] + [grid(c[0]) for c in after] + [grid(t_end)]
vals = [(0.0, 0.0, 0.0)] + [(c[1], c[2], c[3]) for c in after]
segs, k = [], 0
for i, v in enumerate(vals):
    dur = round(bounds[i + 1] - bounds[i], 2)
    if dur <= 0:
        continue
    if any(v):
        k += 1; name = f"c{k:02d}"
    else:
        name = "stand"
    segs.append({"name": name, "vx": v[0], "vy": v[1], "wz": v[2], "dur": dur, "t0": bounds[i]})
bal = [l for l in lean if l[0] < t_sw]
wl = [(round(l[0] - t_sw, 2), l[1], l[2]) for l in lean if t_sw <= l[0] <= t_end]
mean = lambda v: round(sum(v) / len(v), 3) if v else None
med = lambda v: round(sorted(v)[len(v) // 2], 3) if v else None   # the balance baseline: a median (the engage transient does not move it)
spec = ",".join(f"{s['name']}:{s['vx']:g}:{s['vy']:g}:{s['wz']:g}:{s['dur']:g}" for s in segs)
if back is not None:
    spec += f",switch_bal:0:0:0:0,bal_after:0:0:0:{a.switch_back:g}"
plan = {"log": os.path.abspath(a.log), "walk": walk, "balance": balance, "t_switch": round(t_sw, 3), "duration": bounds[-1], "tail_s": a.tail_s,
        "segments": segs, "spec": spec,
        "lean": wl, "balance_lean": {"n": len(bal), "pitch": mean([l[1] for l in bal]), "roll": mean([l[2] for l in bal]),
                         "pitch_med": med([l[1] for l in bal]), "roll_med": med([l[2] for l in bal])},
        "sign": "pitch + = forward (nose down), roll + = right side down (deg); t = seconds since the POLICY SWITCH line"}
if a.until:
    plan["until"] = {"tab_time": a.until, "t": round(t_cut - t_sw, 3)}
if back is not None:
    plan["switch_back"] = back
out = a.out or os.path.join(os.path.dirname(os.path.abspath(a.log)), "replay_plan.json")
json.dump(plan, open(out, "w"), indent=1)
mv = sum(s["dur"] for s in segs if s["name"] != "stand")
print(f"{walk} (balance {balance}): {len(segs)} segments, {plan['duration']:.1f} s after the switch ({mv:.1f} s moving, {len(after)} commands), "
      f"{len(wl)} LEAN samples; balance before the switch roll {plan['balance_lean']['roll']} pitch {plan['balance_lean']['pitch']} (n {len(bal)}) -> {out}"
      + (f"; cut at {a.until} (t {plan['until']['t']:+.2f} s)" if a.until else "")
      + (f"; switch back to {back['to']}: requested t {back['t_request']:.2f} s, robot switched {back['t_switch_robot']:.2f} s (gate "
         f"{back['gate_s']:.2f} s), the rig requests it at the request time and stands {back['after_s']:g} s on the balance" if back else ""))
