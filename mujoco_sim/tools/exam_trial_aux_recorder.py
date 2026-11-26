#!/usr/bin/env python3
"""exam_trial_aux_recorder.py -- the extra streams of an exam-trial recording (2026-11-26, tools/exam_trial_record.sh).

Beside tools/sim_state_recorder.py (base pose + 27 joints at 50 Hz = the replay), two passive BEST-EFFORT readers on the rig's SDK domain:
  <out>_cmd.bin  float32 rows [t, q_target[m]...]   from rt/lockstep/cmd (the lock-step COMPACT transport: hex of uint32 tick (sim ms)
                 + float32 q[m] + float32 tau[m], the motor targets the sim applies), decimated to one row per --cmd-dt sim s
  <out>_aux.bin  float64 rows [t, fcL, fcR, flx, fly, flz, frx, fry, frz, vx, vy, vz, wx, wy, wz]   from rt/sim_base_pose (50 Hz of sim
                 time): foot-vs-floor normal force (N), foot body world positions, base linear (world) / angular velocity
Column names in <out>_cmd.json / <out>_aux.json. Nothing is written to the rig; a best-effort reader never back-pressures a writer.
A lost wire sample shows as a missing row (the cmd stream is ~500 messages per sim s; rows are kept by sim time, not by count).

  ~/miniconda3/envs/tv/bin/python tools/exam_trial_aux_recorder.py --domain 61 --out logs/exam_video/<stamp>/aux
Stops on SIGINT / SIGTERM.
"""
import argparse
import json
import os
import signal
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
AUX_COLS = ["t", "fcL", "fcR", "flx", "fly", "flz", "frx", "fry", "frz", "vx", "vy", "vz", "wx", "wy", "wz"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--domain", type=int, required=True, help="the rig's SDK DDS domain (instance k -> 1 + k)")
    ap.add_argument("--out", required=True, help="output path prefix (<out>_cmd.bin/.json, <out>_aux.bin/.json)")
    ap.add_argument("--cmd-dt", type=float, default=0.01, help="keep one motor-target row per this many sim s (0.01 = 100 Hz)")
    ap.add_argument("--dds-config", default=os.path.join(HERE, "cyclonedds_lo.xml"))
    a = ap.parse_args()

    os.environ.setdefault("CYCLONEDDS_URI", "file://" + os.path.abspath(a.dds_config))
    a.out = os.path.abspath(a.out)
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    os.chdir(os.path.dirname(a.out))
    from cyclonedds.domain import DomainParticipant
    from cyclonedds.qos import Policy, Qos
    from cyclonedds.sub import DataReader
    from cyclonedds.topic import Topic
    from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_

    dp = DomainParticipant(a.domain)
    qos = Qos(Policy.Reliability.BestEffort, Policy.History.KeepLast(8000))
    rd_cmd = DataReader(dp, Topic(dp, "rt/lockstep/cmd", String_), qos=qos)
    rd_pose = DataReader(dp, Topic(dp, "rt/sim_base_pose", String_), qos=qos)

    stop = {"f": False}
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stop.__setitem__("f", True))

    fh_cmd = fh_aux = None; m_cmd = None; n_cmd = n_aux = n_cmd_seen = 0; last_tick = None; t_last_print = time.time()
    keep_ms = max(1, int(round(a.cmd_dt * 1000)))
    print(f"[aux] rt/lockstep/cmd (1 row / {keep_ms} ms) + rt/sim_base_pose on domain {a.domain} -> {a.out}_cmd.bin, {a.out}_aux.bin", flush=True)
    while not stop["f"]:
        got = False
        try:
            cs = rd_cmd.take(N=1024)
        except Exception as e:  # noqa: BLE001
            print(f"[aux] cmd take failed: {e}", flush=True); cs = []
        rows = []
        for smp in cs:
            h = getattr(smp, "data", None)
            if not h or len(h) % 2 or len(h) < 8:
                continue
            n_cmd_seen += 1
            b = bytes.fromhex(h)
            tick = int(np.frombuffer(b[:4], dtype="<u4")[0])
            if last_tick is not None and 0 <= tick - last_tick < keep_ms:
                continue
            m = (len(b) - 4) // 8
            if m_cmd is None:
                m_cmd = m
                with open(a.out + "_cmd.json", "w") as jf:
                    json.dump({"cols": ["t"] + [f"q{k}" for k in range(m)], "dtype": "float32", "width": 1 + m, "topic": "rt/lockstep/cmd",
                               "note": "q = the motor position targets in SDK motor order (tick = sim ms)", "keep_ms": keep_ms}, jf)
                fh_cmd = open(a.out + "_cmd.bin", "ab")
            if m != m_cmd:
                continue
            last_tick = tick
            q = np.frombuffer(b[4:4 + 4 * m], dtype="<f4")
            rows.append(np.concatenate([[tick / 1000.0], q]).astype(np.float32))
        if rows:
            np.asarray(rows, dtype=np.float32).tofile(fh_cmd); n_cmd += len(rows); got = True
        try:
            ps = rd_pose.take(N=512)
        except Exception as e:  # noqa: BLE001
            print(f"[aux] pose take failed: {e}", flush=True); ps = []
        rows = []
        for smp in ps:
            try:
                js = json.loads(smp.data)
            except Exception:  # noqa: BLE001
                continue
            if "fc" not in js or "fl" not in js or "fr" not in js:
                continue
            rows.append([js["t"], *js["fc"][:2], *js["fl"][:3], *js["fr"][:3], *js.get("v", [np.nan] * 3)[:3], *js.get("w", [np.nan] * 3)[:3]])
        if rows:
            if fh_aux is None:
                with open(a.out + "_aux.json", "w") as jf:
                    json.dump({"cols": AUX_COLS, "dtype": "float64", "width": len(AUX_COLS), "topic": "rt/sim_base_pose"}, jf)
                fh_aux = open(a.out + "_aux.bin", "ab")
            np.asarray(rows, dtype=np.float64).tofile(fh_aux); n_aux += len(rows); got = True
        if not got:
            time.sleep(0.003)
        if time.time() - t_last_print > 30:
            t_last_print = time.time()
            for f in (fh_cmd, fh_aux):
                if f:
                    f.flush()
            print(f"[aux] cmd seen {n_cmd_seen} kept {n_cmd} (last sim t {None if last_tick is None else last_tick / 1000.0}), aux {n_aux}", flush=True)
    for f in (fh_cmd, fh_aux):
        if f:
            f.close()
    print(f"[aux] done: cmd seen {n_cmd_seen} kept {n_cmd}, aux {n_aux}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
