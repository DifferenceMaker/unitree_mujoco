#!/usr/bin/env python3
"""bag_read.py <bag dir> [<bag dir> ...] [--csv] [--force] -- a robot rosbag2 (sqlite3, CDR) as numpy, WITHOUT a ROS install
(real2sim, 2026-11-24).

The Bag tab (super_script_konsole.sh) records the robot stack on pc4 into ~/robot_bags/bag_<stamp>_<policies>/<name>_0.db3 (ROS 2
Humble, FastDDS, storage sqlite3: table messages(topic_id, timestamp = the recorder's receive time in ns since the epoch, data = CDR)).
This reads it with python's sqlite3 (read-only, immutable: the bag is never written) and a small little-endian CDR decoder for the
message types the stack uses (std_msgs Float32MultiArray / String / Bool / Int32, nav_msgs Odometry), and caches the result as
<bag dir>/bag_read.npz (rebuilt when the .db3 is newer, or with --force).

Record layouts (the stack, branch MM):
  /BridgeModule/joints_imu_b   BridgeModule/main/getters/lococlient/get_joints_imu.py, ~500 Hz:
                               [q 0:27, dq 27:54, tau_est 54:81, imu quat wxyz 81:85, gyro 85:88, acc 88:91, ts 91 (CLOCK_MONOTONIC
                               ms mod 100 s), battery 92:95, anchor 95:98, arm wish 98:104], 27 = the SDK motor order = the MJCF order.
                               On the REAL robot q is ENCODER-CORRECTED: q = reported - offset, offset = encoder_offsets.json (table C)
                               -- the angle the policy sees, the stack's best estimate of the TRUE joint angle (config.py: always on
                               unless BRIDGE_SIM=1 / --sim; the Bridge prints "ENCODER OFFSET CORRECT ... table C" at start).
                               The IMU is the torso IMU (the MJCF's "imu" site sits on torso_link, above the waist-yaw joint).
  /MovementModule/policy_io    50 Hz, [stamp_ms100, obs ..., action ...] of the ACTIVE policy (the width changes at the switch when
                               the two policies' obs differ)
  /MovementModule/cmd_applied  50 Hz while engaged, [vx, vy, wz_sent (after the yaw-hold), wz_user, stamp_ms100]
  /MovementModule/policy_active  the active policy's name, published on change: the 2nd message = the POLICY SWITCH
  /dog_odom                    nav_msgs/Odometry, ~500 Hz: Unitree's own base pose / velocity estimate (frame odom -> robot_center)
  /lio_sam_ros2/mapping/re_location_odometry   nav_msgs/Odometry, ~25 Hz (2026-12-01): the localiser's pose of the robot in the saved
                               map -> odo/<topic>_t / _pos / _quat / ... (every Odometry topic other than /dog_odom gets its own keys;
                               until VERSION 2 a second Odometry topic overwrote odom_*); localiser(B) -> t, x, y, yaw
  /DecisionModule/homing_status  String "phase=..,ws=..,d_work=..,along=..,lat=..,dyaw_deg=..,reason=.." -> homing_status(B)
Every other Float32MultiArray topic is kept as f32/<topic> (t + rows, NaN-padded to the widest message), every String as str/<topic>.
Pairing a bag with its tab folder (tab_dir_of / bag_dir_of): the same stamp, or -- since 2026-12-01 the Bag tab starts ~10 s after
the session's tab folder (tabs 141038 / bag 141048) -- the same date and name with the bag 0..60 s after the tabs.

The lean, as MovementModule's LEAN line (main.py: projected gravity g_b = R^T (0, 0, -1) from the IMU quaternion):
    pitch = asin(g_b,x),  roll = asin(-g_b,y)      (deg; pitch + = forward, roll + = right side down)
Worked: a quaternion rolled 1 deg right side down gives g_b,y = -sin(1 deg) = -0.01745 -> roll +1.00 deg.

Library use (tools/replay_video.py): load(bag_dir) -> dict of arrays; lean_of(quat); find_switch(B); align(B, plan); lean_csv(...).
"""
import argparse
import glob
import json
import os
import re
import sqlite3
import struct
import sys

import numpy as np

JI = "/BridgeModule/joints_imu_b"
PIO = "/MovementModule/policy_io"
CMD = "/MovementModule/cmd_applied"
CMDVEL = "/MovementModule/cmd_vel"
PACT = "/MovementModule/policy_active"
ODOM = "/dog_odom"
LOC = "/lio_sam_ros2/mapping/re_location_odometry"
HSTAT = "/DecisionModule/homing_status"
NPZ = "bag_read.npz"
VERSION = 2          # 2 (2026-12-01): every Odometry topic other than /dog_odom under odo/<topic>_* (a cache of version 1 is re-decoded)


# ── CDR (little-endian, XCDR1 plain): alignment counts from the payload start, after the 4-byte encapsulation header ─────────────
class Cdr:
    def __init__(self, buf):
        if buf[1] != 0x01:
            raise ValueError(f"not CDR little-endian (encapsulation {buf[:4].hex()})")
        self.b, self.p = buf, 4

    def _al(self, n):
        r = (self.p - 4) % n
        if r:
            self.p += n - r

    def u32(self):
        self._al(4); v = struct.unpack_from("<I", self.b, self.p)[0]; self.p += 4; return v

    def i32(self):
        self._al(4); v = struct.unpack_from("<i", self.b, self.p)[0]; self.p += 4; return v

    def string(self):
        n = self.u32(); s = self.b[self.p:self.p + n]; self.p += n
        return s.rstrip(b"\0").decode("utf-8", "replace")

    def f64(self, n):
        self._al(8); v = np.frombuffer(self.b, "<f8", n, self.p); self.p += 8 * n; return v

    def f32seq(self):
        n = self.u32(); self._al(4); v = np.frombuffer(self.b, "<f4", n, self.p); self.p += 4 * n; return v


def dec_f32arr(buf):
    c = Cdr(buf)
    for _ in range(c.u32()):          # MultiArrayLayout.dim[]: label, size, stride
        c.string(); c.u32(); c.u32()
    c.u32()                           # data_offset
    return c.f32seq()


def dec_odom(buf):
    c = Cdr(buf)
    sec, nsec = c.i32(), c.u32()
    c.string(); c.string()            # frame_id, child_frame_id
    pos = c.f64(3); ori = c.f64(4); c.f64(36)
    lin = c.f64(3); ang = c.f64(3); c.f64(36)
    return sec + nsec * 1e-9, pos, np.array([ori[3], ori[0], ori[1], ori[2]]), lin, ang    # quaternion -> wxyz


def dec_string(buf):
    return Cdr(buf).string()


def dec_scalar(buf, typ):
    if typ.endswith("Bool"):
        return float(buf[4])
    return float(struct.unpack_from("<i", buf, 4)[0])


def db_files(bag):
    """the bag's storage files: *.db3, or *.db3.zstd (the Bag tab records with --compression-mode file --compression-format zstd
    since 2026-12-01: a 300 MB run closes as ~50 MB). A compressed file is listed as it is; _open_db unpacks it on the fly."""
    f = sorted(glob.glob(os.path.join(bag, "*.db3")))
    f += [z for z in sorted(glob.glob(os.path.join(bag, "*.db3.zstd"))) if z[:-5] not in f]
    if not f:
        raise FileNotFoundError(f"no .db3 / .db3.zstd in {bag}")
    return f


def _open_db(f):
    """sqlite connection to a bag file (read-only) + the temporary file to delete afterwards (a .zstd is unpacked into the system's
    temp directory with the zstd command line tool; the bag itself is never written)"""
    tmp = None
    if f.endswith(".zstd"):
        import subprocess
        import tempfile
        fd, tmp = tempfile.mkstemp(suffix=".db3", prefix="bag_read_")
        os.close(fd)
        subprocess.run(["zstd", "-d", "-q", "-f", "-o", tmp, f], check=True)
        f = tmp
    return sqlite3.connect(f"file:{os.path.abspath(f)}?mode=ro&immutable=1", uri=True), tmp


def read_bag(bag):
    """decode every message of the bag's .db3 file(s) -> a flat dict of numpy arrays (see the module doc)"""
    topics, raw = {}, {}
    for f in db_files(bag):
        con, tmp = _open_db(f)
        try:
            ids = {i: (n, t) for i, n, t in con.execute("select id, name, type from topics")}
            for i, (n, t) in ids.items():
                topics[n] = t
            for tid, ts, data in con.execute("select topic_id, timestamp, data from messages order by timestamp"):
                raw.setdefault(ids[tid][0], []).append((ts, data))
        finally:
            con.close()
            if tmp:
                os.unlink(tmp)
    out = {"bag": os.path.basename(os.path.normpath(bag)), "version": VERSION, "topics": json.dumps(topics)}
    stats = {}
    for name, msgs in raw.items():
        typ = topics[name]
        t = np.array([m[0] for m in msgs], np.int64)
        stats[name] = (len(t), int(t[0]), int(t[-1]))
        ts = t.astype(np.float64) * 1e-9
        if typ == "std_msgs/msg/Float32MultiArray":
            rows = [dec_f32arr(m[1]) for m in msgs]
            w = np.array([len(r) for r in rows])
            if name == JI:
                M = np.stack([r[:92] for r in rows]).astype(np.float32)
                out.update(ji_t=ts, ji_w=w, ji_q=M[:, 0:27], ji_dq=M[:, 27:54], ji_tau=M[:, 54:81], ji_quat=M[:, 81:85],
                           ji_gyro=M[:, 85:88], ji_acc=M[:, 88:91], ji_ts=M[:, 91])
                if w.min() >= 95:
                    out["ji_batt"] = np.stack([r[92:95] for r in rows]).astype(np.float32)
                continue
            M = np.full((len(rows), int(w.max())), np.nan, np.float32)
            for k, r in enumerate(rows):
                M[k, :len(r)] = r
            key = {PIO: "pio", CMD: "cmd", CMDVEL: "cmdvel"}.get(name, "f32" + name)
            out[key + "_t"], out[key], out[key + "_w"] = ts, M, w
        elif typ == "nav_msgs/msg/Odometry":
            D = [dec_odom(m[1]) for m in msgs]
            p = "odom" if name == ODOM else "odo" + name      # /dog_odom keeps its keys; any other Odometry topic its own
            out.update({p + "_t": ts, p + "_stamp": np.array([d[0] for d in D]), p + "_pos": np.stack([d[1] for d in D]),
                        p + "_quat": np.stack([d[2] for d in D]), p + "_lin": np.stack([d[3] for d in D]), p + "_ang": np.stack([d[4] for d in D])})
        elif typ == "std_msgs/msg/String":
            out["str" + name + "_t"] = ts
            out["str" + name] = np.array([dec_string(m[1]) for m in msgs])
        elif typ in ("std_msgs/msg/Bool", "std_msgs/msg/Int32"):
            out["val" + name + "_t"] = ts
            out["val" + name] = np.array([dec_scalar(m[1], typ) for m in msgs])
    out["stats"] = json.dumps(stats)
    return out


def load(bag, force=False, quiet=True):
    """the bag's arrays, from the npz cache when it is current (decoding a 180 MB bag takes ~20 s)"""
    bag = os.path.normpath(os.path.expanduser(bag))
    npz = os.path.join(bag, NPZ)
    newest = max(os.path.getmtime(f) for f in db_files(bag))
    if not force and os.path.exists(npz) and os.path.getmtime(npz) >= newest:
        z = np.load(npz, allow_pickle=False)
        B = {k: z[k] for k in z.files}
        if int(B.get("version", 0)) == VERSION:
            B = {k: (str(v) if v.ndim == 0 and v.dtype.kind == "U" else v) for k, v in B.items()}
            B["dir"] = bag
            return B
    if not quiet:
        print(f"[bag] decoding {bag} ...", flush=True)
    B = read_bag(bag)
    tmp = npz + ".part.npz"
    np.savez_compressed(tmp, **B)
    os.replace(tmp, npz)
    B["dir"] = bag
    return B


# ── the lean, exactly as MovementModule's LEAN line ─────────────────────────────────────────────────────────────────────────────
def proj_gravity(quat):
    """balance_contract.quat_rotate_inverse_gravity, vectorised: world (0, 0, -1) in the body frame, quaternions wxyz [n, 4]"""
    q = np.asarray(quat, np.float64)
    w, v = q[:, 0:1], q[:, 1:4]
    g = np.array([0.0, 0.0, -1.0])
    a = g * (2.0 * w * w - 1.0)
    b = 2.0 * w * np.cross(v, g)
    c = 2.0 * v * (v @ g)[:, None]
    return a - b + c


def lean_of(quat):
    """(roll, pitch) in deg of IMU quaternions [n, 4] wxyz: roll + = right side down, pitch + = forward (MovementModule main.py)"""
    g = proj_gravity(quat)
    return np.degrees(np.arcsin(np.clip(-g[:, 1], -1, 1))), np.degrees(np.arcsin(np.clip(g[:, 0], -1, 1)))


def yaw_of(quat):
    q = np.asarray(quat, np.float64)
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    return np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


# ── the POLICY SWITCH inside the bag, cross-checked with the tab log ────────────────────────────────────────────────────────────
TLOG = re.compile(r"^(\d\d):(\d\d):(\d\d)\.(\d+) ")
ROSLOG = re.compile(r"\[(\d{10}\.\d+)\]")
SWITCH = re.compile(r"\] POLICY SWITCH: (\S+) -> (\S+) ")
LEAN = re.compile(r"\] LEAN pitch ([+-][\d.]+) deg \(\w+\)\s+roll ([+-][\d.]+) deg")


STAMP = re.compile(r"^(\d{4}-\d\d-\d\d)_(\d\d)(\d\d)(\d\d)_(.*)$")
PAIR_S = 60.0          # the Bag tab starts at most this long after the session's tab folder (2026-12-01: 9-10 s)


def _pair(name, folder, prefix, lo, hi):
    """the entry prefix + <stamp>_<name> in folder whose stamp is lo..hi s after the given <date>_<HHMMSS>_<name> (same date and
    name), the nearest one; the exact stamp wins"""
    m = STAMP.match(name)
    if not m:
        return None
    exact = os.path.join(folder, prefix + name)
    if os.path.isdir(exact):
        return exact
    s0 = int(m.group(2)) * 3600 + int(m.group(3)) * 60 + int(m.group(4))
    best = None
    for c in glob.glob(os.path.join(folder, f"{prefix}{m.group(1)}_*_{m.group(5)}")):
        k = STAMP.match(os.path.basename(c)[len(prefix):])
        if not k or k.group(5) != m.group(5) or not os.path.isdir(c):
            continue
        dt = int(k.group(2)) * 3600 + int(k.group(3)) * 60 + int(k.group(4)) - s0
        if lo <= dt <= hi and (best is None or abs(dt) < best[0]):
            best = (abs(dt), c)
    return best[1] if best else None


def tab_dir_of(bag):
    """~/robot_recordings/tabs_<stamp>_<name> of ~/robot_bags/bag_<stamp>_<name> (the same session): the same stamp, or the tab folder
    of the same date and name 0..60 s BEFORE the bag (2026-12-01: tabs_..._141038 / bag_..._141048)"""
    name = os.path.basename(os.path.normpath(bag))
    if not name.startswith("bag_"):
        return None
    return _pair(name[4:], os.path.expanduser("~/robot_recordings"), "tabs_", -PAIR_S, 0)


def bag_dir_of(tab_dir, bags="~/robot_bags"):
    """the inverse: ~/robot_bags/bag_<stamp>_<name> of a tab folder (the same stamp, or the bag 0..60 s after the tab folder) or None"""
    name = os.path.basename(os.path.normpath(tab_dir))
    if not name.startswith("tabs_"):
        return None
    return _pair(name[5:], os.path.expanduser(bags), "bag_", 0, PAIR_S)


def localiser(B):
    """the localiser's pose of the robot in the saved map (LOC, nav_msgs/Odometry): t (bag epoch s), x, y (m), yaw (rad) or None"""
    k = "odo" + LOC
    if k + "_t" not in B:
        return None
    return {"t": B[k + "_t"], "x": B[k + "_pos"][:, 0].astype(np.float64), "y": B[k + "_pos"][:, 1].astype(np.float64),
            "yaw": yaw_of(B[k + "_quat"]), "stamp": B[k + "_stamp"]}


def homing_status(B):
    """the DecisionModule's homing status (HSTAT, String "phase=APPROACH,ws=T1,d_work=0.123,along=..,lat=..,dyaw_deg=..,reason=-")
    -> list of (t, {key: value}); numbers as float where they parse"""
    k = "str" + HSTAT
    if k not in B:
        return []
    out = []
    for t, s in zip(B[k + "_t"], B[k]):
        d = {}
        for it in str(s).split(","):
            kk, _, v = it.partition("=")
            try:
                d[kk.strip()] = float(v)
            except ValueError:
                d[kk.strip()] = v.strip()
        out.append((float(t), d))
    return out


def tsec(m):
    return int(m.group(1)) * 3600 + int(m.group(2)) * 60 + int(m.group(3)) + float("0." + m.group(4))


def tab_clock_offset(tab_dir, B):
    """tab-log clock (s of the local day) minus the bag clock (epoch s), from the Bag tab's own rosbag2 lines, each carrying both
    stamps: the tab stamp is when the line reached the operator's terminal, the [epoch] stamp when rosbag2 wrote it on pc4.
    The minimum over the lines = the clock offset + the smallest transport delay. Returns (offset, spread, n) or None."""
    f = os.path.join(tab_dir, "Bag.log")
    if not os.path.exists(f):
        return None
    d = []
    for line in open(f, errors="replace"):
        m, r = TLOG.match(line), ROSLOG.search(line)
        if m and r:
            e = float(r.group(1))
            d.append(tsec(m) - (e % 86400.0))      # both as s of the day (UTC for the bag): the offset holds the time zone
    if not d:
        return None
    d = np.array(d)
    return float(d.min()), float(np.percentile(d, 90) - d.min()), len(d)


def tab_events(tab_dir):
    """the MovementModule tab log: the POLICY SWITCH time + names, and the LEAN lines (tab time, pitch, roll)"""
    sw, lean = None, []
    for line in open(os.path.join(tab_dir, "MovementModule.log"), errors="replace"):
        m = TLOG.match(line)
        if not m:
            continue
        s = SWITCH.search(line)
        if s and sw is None:
            sw = (tsec(m), s.group(1), s.group(2))
        l_ = LEAN.search(line)
        if l_:
            lean.append((tsec(m), float(l_.group(1)), float(l_.group(2))))
    return sw, np.array(lean) if lean else np.zeros((0, 3))


def find_switch(B):
    """the walk policy's take-over inside the bag. Primary: the /MovementModule/policy_active message that names a NEW policy
    (published by MovementModule the moment it switches). Cross-check: the first policy_io record of the new width (the walk
    policy's obs + action), if the widths differ. Returns dict(t = epoch s, walk, balance, t_width, w_before, w_after)"""
    key = "str" + PACT
    if key not in B or len(B[key]) < 2:
        raise RuntimeError(f"{B['bag']}: no policy switch on {PACT} ({len(B.get(key, []))} messages)")
    names, ts = list(B[key]), B[key + "_t"]
    k = next(i for i in range(1, len(names)) if names[i] != names[0])
    out = {"t": float(ts[k]), "balance": names[0], "walk": names[k], "t_width": None, "w_before": None, "w_after": None}
    if "pio_w" in B:
        w, t = B["pio_w"], B["pio_t"]
        ch = np.nonzero(np.diff(w) != 0)[0]
        if len(ch):
            j = ch[0] + 1
            out.update(t_width=float(t[j]), w_before=int(w[j - 1]), w_after=int(w[j]))
    return out


def align(B, plan=None, tab_dir=None):
    """t = 0 of the replay clock on the bag clock (the policy_active switch), and its cross-checks:
      tab      the tab log's POLICY SWITCH line mapped through the tab-clock offset of the Bag tab's own lines
      cmd      the first non-zero command in cmd_applied minus the plan's first command segment t0 (both after the switch)
      lean     the shift that best puts the bag's lean on the tab log's LEAN lines (each LEAN line prints the value of one step)
    -> dict with t_switch (epoch s) and each residual in s (positive = that estimate is LATER than the bag's own switch)"""
    sw = find_switch(B)
    r = {"t_switch": sw["t"], "walk": sw["walk"], "balance": sw["balance"], "width": (sw["w_before"], sw["w_after"]),
         "res_width": None if sw["t_width"] is None else sw["t_width"] - sw["t"], "res_tab": None, "res_cmd": None, "res_lean": None,
         "clock": None, "lean_check": None}
    if plan is not None and "cmd" in B:
        c = B["cmd"]
        nz = np.nonzero((np.abs(c[:, 0]) + np.abs(c[:, 1]) + np.abs(c[:, 3])) > 1e-6)[0]
        nz = nz[B["cmd_t"][nz] > sw["t"]]
        first = next((s for s in plan["segments"] if s["vx"] or s["vy"] or s["wz"]), None)
        if len(nz) and first is not None:
            r["res_cmd"] = float(B["cmd_t"][nz[0]] - sw["t"] - first["t0"])
    tab_dir = tab_dir or tab_dir_of(B["dir"])
    if tab_dir:
        tsw, lean = tab_events(tab_dir)
        off = tab_clock_offset(tab_dir, B)
        if off:
            r["clock"] = {"offset_s": off[0], "spread_s": off[1], "n": off[2]}
        if tsw and off:
            t_bag_day = sw["t"] % 86400.0
            r["res_tab"] = float((tsw[0] - off[0]) - t_bag_day)
            r["res_tab"] -= round(r["res_tab"] / 3600.0) * 3600.0
        if tsw and len(lean):
            roll, pitch = lean_of(B["ji_quat"])
            tb = B["ji_t"] - sw["t"]
            tl = lean[:, 0] - tsw[0]
            ok = (tl > tb[0] + 1) & (tl < tb[-1] - 1)
            best = None
            for lag in np.arange(-0.5, 0.5001, 0.002):            # bag time of a LEAN line = its tab time since the switch + lag
                e = np.interp(tl[ok] + lag, tb, roll) - lean[ok, 2]
                f = np.interp(tl[ok] + lag, tb, pitch) - lean[ok, 1]
                s = float(np.sqrt(np.mean(e ** 2 + f ** 2)))
                if best is None or s < best[1]:
                    best = (float(lag), s)
            r["res_lean"] = best[0]
            e = np.interp(tl[ok], tb, roll) - lean[ok, 2]
            f = np.interp(tl[ok], tb, pitch) - lean[ok, 1]
            eb = np.interp(tl[ok] + best[0], tb, roll) - lean[ok, 2]
            r["lean_check"] = {"n": int(ok.sum()), "roll_absmax_at0": float(np.abs(e).max()), "roll_rms_at0": float(np.sqrt(np.mean(e ** 2))),
                               "pitch_absmax_at0": float(np.abs(f).max()), "roll_absmax_best": float(np.abs(eb).max()),
                               "roll_rms_best": float(np.sqrt(np.mean(eb ** 2))), "rms_best": best[1],
                               "samples": [(float(a), float(b), float(c)) for a, b, c in zip(tl[ok], lean[ok, 2], np.interp(tl[ok], tb, roll))]}
    return r


def trailing_mean(t, v, win=1.0):
    """the mean of v over (t_i - win, t_i] for every i, O(n) with a cumulative sum (replay_gap.py's pairing window)"""
    c = np.concatenate([[0.0], np.cumsum(v, dtype=np.float64)])
    j = np.searchsorted(t, t - win, side="right")
    i = np.arange(len(t)) + 1
    return (c[i] - c[j]) / (i - j)


def robot_series(B, t_switch, baseline):
    """the robot's lean on the replay clock, at the Bridge's full rate: t (s since the switch), roll / pitch relative to the given
    balance baseline (roll_med, pitch_med; deg), their 1 s trailing means, yaw rate (gyro z, rad/s)"""
    roll, pitch = lean_of(B["ji_quat"])
    t = B["ji_t"] - t_switch
    keep = np.concatenate([[True], np.diff(t) > 0])
    t, roll, pitch = t[keep], roll[keep] - baseline[0], pitch[keep] - baseline[1]
    return {"t": t, "roll": roll, "pitch": pitch, "roll1": trailing_mean(t, roll), "pitch1": trailing_mean(t, pitch),
            "wz": B["ji_gyro"][keep, 2].astype(np.float64)}


def odom_live(B):
    """False when /dog_odom carries nothing (all zero: Unitree's estimator does not run under our controller -- every bag so far)"""
    return "odom_t" in B and bool(np.any(B["odom_lin"]) or np.any(B["odom_pos"]))


def lean_csv(B, t_switch, baseline, path, hz=50.0, extra=None):
    """<bag dir>/robot_lean_50hz.csv: t since the switch, roll, pitch (deg, raw IMU and relative to the balance baseline), yaw rate
    (gyro z, rad/s), dog_odom's base velocity (body frame vx, vy; m/s) when it is live, and extra = {name: (t since the switch, v)}
    columns (tools/replay_robot.py: the leg-odometry velocity) -- each the mean over its 20 ms bin"""
    S = robot_series(B, t_switch, (0.0, 0.0))
    t = S["t"]
    edges = np.arange(np.ceil(t[0] * hz) / hz, t[-1], 1.0 / hz)
    idx = np.searchsorted(t, edges)
    def binmean(v):
        c = np.concatenate([[0.0], np.cumsum(v)])
        n = np.diff(idx)
        with np.errstate(invalid="ignore", divide="ignore"):
            return (c[idx[1:]] - c[idx[:-1]]) / np.where(n > 0, n, np.nan)
    tc = edges[1:]
    cols = {"t": tc, "roll_raw": binmean(S["roll"]), "pitch_raw": binmean(S["pitch"])}
    cols["roll"] = cols["roll_raw"] - baseline[0]
    cols["pitch"] = cols["pitch_raw"] - baseline[1]
    cols["yaw_rate"] = binmean(S["wz"])
    srcs = dict(extra or {})
    if odom_live(B):
        srcs.update(odom_vx=(B["odom_t"] - t_switch, B["odom_lin"][:, 0]), odom_vy=(B["odom_t"] - t_switch, B["odom_lin"][:, 1]))
    for name, (to, v) in srcs.items():
        io = np.searchsorted(to, edges)
        c = np.concatenate([[0.0], np.cumsum(v)])
        n = np.diff(io)
        with np.errstate(invalid="ignore", divide="ignore"):
            cols[name] = (c[io[1:]] - c[io[:-1]]) / np.where(n > 0, n, np.nan)
    with open(path, "w") as f:
        f.write(f"# {B['bag']}: the robot's lean at {hz:g} Hz (20 ms bin means of /BridgeModule/joints_imu_b, ~500 Hz), t = s since the "
                f"POLICY SWITCH (bin end); roll / pitch deg as MovementModule's LEAN (roll + = right side down, pitch + = forward), "
                f"*_raw = the IMU's own reading, roll / pitch = minus the balance-stand baseline roll {baseline[0]:+.3f} pitch "
                f"{baseline[1]:+.3f} (replay_gap.py's: the median of the tab log's LEAN lines before the switch); yaw_rate = gyro z "
                f"rad/s" + ("; odom_vx / odom_vy = /dog_odom twist (body frame, m/s)" if odom_live(B) else "; /dog_odom is all zero in this bag (not used)")
                + ("; legodo_vx / legodo_vy = the leg-odometry base velocity (body frame, m/s; tools/replay_robot.py: the stance foot held "
                   "on the floor)" if extra and "legodo_vx" in extra else "") + "\n")
        keys = list(cols)
        f.write(",".join(keys) + "\n")
        for i in range(len(tc)):
            f.write(",".join("" if cols[k][i] != cols[k][i] else (f"{cols[k][i]:.3f}" if k == "t" else f"{cols[k][i]:.4f}") for k in keys) + "\n")
    return len(tc)


# ── the summary ──────────────────────────────────────────────────────────────────────────────────────────────────────────────────
def summary(B):
    st = json.loads(str(B["stats"]))
    tp = json.loads(str(B["topics"]))
    t0 = min(v[1] for v in st.values()) * 1e-9
    t1 = max(v[2] for v in st.values()) * 1e-9
    print(f"## {B['bag']}: {t1 - t0:.1f} s, {sum(v[0] for v in st.values())} messages, {len(st)} topics with data")
    print(f"{'topic':38s} {'type':34s} {'n':>7s} {'Hz':>7s} {'from':>7s} {'to':>7s} {'dt med':>8s} {'dt max':>8s} {'gaps>5x':>7s}")
    for name in sorted(st, key=lambda n: -st[n][0]):
        n, a, b = st[name]
        key = {JI: "ji_t", PIO: "pio_t", CMD: "cmd_t", CMDVEL: "cmdvel_t", ODOM: "odom_t"}.get(name)
        cand = [key] if key else ["f32" + name + "_t", "str" + name + "_t", "val" + name + "_t", "odo" + name + "_t"]
        tt = next((B[k] for k in cand if k and k in B), None)
        if tt is not None and len(tt) > 2:
            dt = np.diff(tt)
            med = float(np.median(dt))
            gaps = int((dt > 5 * med).sum())
            hz = (len(tt) - 1) / (tt[-1] - tt[0]) if tt[-1] > tt[0] else 0
            print(f"{name:38s} {tp[name][9:]:34s} {n:7d} {hz:7.1f} {a * 1e-9 - t0:7.1f} {b * 1e-9 - t0:7.1f} {med * 1e3:6.2f}ms "
                  f"{dt.max() * 1e3:6.1f}ms {gaps:7d}")
        else:
            print(f"{name:38s} {tp[name][9:]:34s} {n:7d} {'':>7s} {a * 1e-9 - t0:7.1f} {b * 1e-9 - t0:7.1f}")
    if "ji_w" in B:
        print(f"joints_imu_b width {sorted(set(B['ji_w'].tolist()))}; quat |q| {np.linalg.norm(B['ji_quat'], axis=1).min():.4f} .. "
              f"{np.linalg.norm(B['ji_quat'], axis=1).max():.4f}")
    if "pio_w" in B:
        print(f"policy_io widths {sorted(set(B['pio_w'].tolist()))}")
    k = "str" + PACT
    if k in B:
        print("policy_active: " + ", ".join(f"{t - t0:.3f} s {n}" for t, n in zip(B[k + "_t"], B[k])))
    if "odom_t" in B:
        print("/dog_odom: " + ("live" if odom_live(B) else "ALL ZERO (pose and twist): Unitree's estimator is not running, not usable"))
    L = localiser(B)
    if L is not None:
        d = np.hypot(np.diff(L["x"]), np.diff(L["y"]))
        print(f"{LOC}: {len(L['t'])} poses, x {L['x'].min():+.3f} .. {L['x'].max():+.3f}, y {L['y'].min():+.3f} .. {L['y'].max():+.3f} m, "
              f"path {d.sum():.2f} m")
    hs = homing_status(B)
    if hs:
        ph = [hs[0][1].get("phase")] + [d.get("phase") for (_, d), (_, p) in zip(hs[1:], hs[:-1]) if d.get("phase") != p.get("phase")]
        print(f"{HSTAT}: {len(hs)} messages, phases {' -> '.join(str(p) for p in ph)}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("bags", nargs="+")
    ap.add_argument("--force", action="store_true", help="re-decode even when bag_read.npz is current")
    ap.add_argument("--csv", action="store_true", help="also write <bag>/robot_lean_50hz.csv (needs the tab log's replay_plan.json)")
    a = ap.parse_args()
    for bag in a.bags:
        B = load(bag, force=a.force, quiet=False)
        summary(B)
        td = tab_dir_of(bag)
        plan = json.load(open(os.path.join(td, "replay_plan.json"))) if td and os.path.exists(os.path.join(td, "replay_plan.json")) else None
        try:
            r = align(B, plan, td)
        except RuntimeError as e:
            print(f"[align] {e}")
            continue
        f = lambda v: "—" if v is None else f"{v * 1e3:+.0f} ms"
        t0 = min(v[1] for v in json.loads(str(B["stats"])).values()) * 1e-9
        print(f"[switch] {r['balance']} -> {r['walk']} at {r['t_switch'] - t0:.3f} s into the bag (policy_active); residuals: "
              f"policy_io width {r['width'][0]}->{r['width'][1]} {f(r['res_width'])}, tab POLICY SWITCH line {f(r['res_tab'])}"
              + (f" (tab clock - bag clock {r['clock']['offset_s']:+.3f} s, n {r['clock']['n']})" if r["clock"] else "")
              + f", first command vs plan {f(r['res_cmd'])}, LEAN-line fit {f(r['res_lean'])}")
        lc = r["lean_check"]
        if lc:
            print(f"[lean] bag roll vs the tab's {lc['n']} LEAN lines at lag 0: |err| max {lc['roll_absmax_at0']:.3f} rms {lc['roll_rms_at0']:.3f} deg "
                  f"(pitch max {lc['pitch_absmax_at0']:.3f}); at the best lag: roll max {lc['roll_absmax_best']:.3f} rms {lc['roll_rms_best']:.3f}")
        if a.csv:
            if plan is None:
                print("[csv] no replay_plan.json next to the tab log: no baseline, skipped")
                continue
            bl = (plan["balance_lean"]["roll_med"], plan["balance_lean"]["pitch_med"])
            p = os.path.join(B["dir"], "robot_lean_50hz.csv")
            n = lean_csv(B, r["t_switch"], bl, p)
            print(f"[csv] {p}: {n} rows, baseline roll {bl[0]:+.3f} pitch {bl[1]:+.3f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
