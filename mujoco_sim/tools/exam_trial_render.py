#!/usr/bin/env python3
"""exam_trial_render.py -- ONE homing trial of an exam re-run as a video with its numbers on every frame (2026-11-26).

Input: a record dir of tools/exam_trial_record.sh (state.bin/.json = rt/sim_base_pose at 50 Hz of sim time: base pose + 27 joints;
aux_aux.* = foot forces / foot positions; aux_cmd.* = the motor targets; trials.jsonl = the commander's records; traj/<file>.csv =
its 10 Hz trajectory per trial; teleports.txt; meta.json).
Scene: the rig's own scene XML (default scene_comx06_armature_hand790_desk.xml: the robot + the desk, top 0.80 x 1.20 m, near edge
centre (0.35, 0)), replayed KINEMATICALLY (qpos set per frame, mj_forward only; no physics). Floor marks: the approach axis (y = 0, the
commander's goal line), the stop pose (pelvis target = edge - stop_dist - 0.15 m torso front) as a green disc of radius TOL_XY 0.03 m
with a heading tick, the pelvis's floor point (orange) and its trail.
Overlay (from the run's 10 Hz trajectory, held at the last row): trial, result, phase, trial time (0 = the goto) + sim time, commanded
vx / vy / wz, measured (sim truth, body frame) vx / vy / wz, along / lateral / heading error (+ lateral = the goal is to the robot's
left); --feet adds the sole clearance (lowest collision-mesh vertex above the floor, forward kinematics of the recorded joints) and the
foot-floor normal force per foot. A phase bar with a cursor runs along the bottom.
Cameras: --view track = fixed azimuth / elevation, look-at and distance follow the robot so the robot, the stop mark and the desk's near
edge stay framed (smoothed, never clipped); --view feet = a low camera near the legs, following the pelvis (heavily smoothed), at
--az-rel deg from the robot's heading (0 = from behind).

  MUJOCO_GL=egl ~/miniconda3/envs/tv/bin/python tools/exam_trial_render.py --rec logs/exam_video/<dir> --trial 3 --speed 4 --out "trial 3.mp4"
  ... --t0 60 --t1 75 --view feet --feet --speed 1 --fps 50      a real-time close-up of trial time 60-75 s
  ... --stills 0.1,0.5,0.9                                       PNG stills at these fractions of the clip instead of a video
  ... --stats 2:11,30:120                                        body-motion numbers per trial-time window (feet, sway, targets), no video
Window default: the teleport (2 s before the goto) to the result + --tail-s.
"""
import argparse
import csv
import json
import math
import os
import re
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SCENES = os.path.abspath(os.path.join(HERE, "..", "..", "unitree_robots", "h1_2"))
TELE_RE = re.compile(r"teleport to \(([-\d.]+), ([-\d.]+), ([-\d.]+)\) at t=([\d.]+), goto at t=([\d.]+)")
FONT_M = "/usr/share/fonts/truetype/noto/NotoSansMono-Regular.ttf"
FONT_MB = "/usr/share/fonts/truetype/noto/NotoSansMono-Bold.ttf"
EDGE = np.array([0.35, 0.0])          # the desk's near edge centre (the commander's goal); approach heading 0 = +x
TOL_XY, TOL_YAW_DEG, TORSO_FRONT = 0.03, 2.0, 0.15
PHASE_COL = {"FAR": "#4cc9f0", "CORNER": "#7fb3ff", "ALIGN": "#9b7bff", "APPROACH": "#ff8c1a", "PULSE": "#ff4d4d", "HOLD": "#a7e22e",
             "SWITCHING": "#ffd23f", "SETTLE": "#1ecbc1", "TELEPORT": "#888888"}
LEG = ["hip_yaw", "hip_pitch", "hip_roll", "knee", "ankle_pitch", "ankle_roll"]


def hex_rgba(h, a=1.0):
    h = h.lstrip("#")
    return np.array([int(h[i:i + 2], 16) / 255.0 for i in (0, 2, 4)] + [a], dtype=np.float32)


# ───────────────────────────── data ─────────────────────────────
def load_bin(path_noext, dtype):
    meta = json.load(open(path_noext + ".json"))
    W = meta["width"]
    raw = np.fromfile(path_noext + ".bin", dtype=dtype)
    raw = raw[: (len(raw) // W) * W].reshape(-1, W).astype(np.float64)
    raw = raw[np.argsort(raw[:, 0], kind="stable")]
    return raw[np.concatenate([[True], np.diff(raw[:, 0]) > 1e-6])], meta


def load_rec(rec):
    R = {"dir": rec, "meta": json.load(open(os.path.join(rec, "meta.json")))}
    R["state"], _ = load_bin(os.path.join(rec, "state"), np.float64)
    for key, dt in (("aux", np.float64), ("cmd", np.float32)):
        p = os.path.join(rec, f"aux_{key}")
        R[key] = load_bin(p, dt)[0] if os.path.exists(p + ".bin") else None
    R["trials"] = {r["trial"]: r for r in (json.loads(l) for l in open(os.path.join(rec, "trials.jsonl")) if l.strip())}
    R["teleports"] = []
    tp = os.path.join(rec, "teleports.txt")
    if os.path.exists(tp):
        for line in open(tp, errors="replace"):
            m = TELE_RE.search(line)
            if m:
                R["teleports"].append(tuple(float(v) for v in m.groups()))
    return R


def load_traj(rec, r):
    p = os.path.join(rec, "traj", r.get("traj_file") or "")
    if not r.get("traj_file") or not os.path.exists(p):
        return None
    rows = list(csv.DictReader(open(p)))
    out = {"phase": [x["phase"] for x in rows]}
    for k in rows[0]:
        if k != "phase":
            out[k] = np.array([float(x[k]) if x[k] not in ("", "nan") else np.nan for x in rows])
    return out


def trial_times(R, r):
    """absolute sim times: the teleport, the goto (= the record's t_start), the result"""
    t_goto = float(r["t_start"])
    cand = [tp for tp in R["teleports"] if abs(tp[4] - t_goto) < 0.05]
    return (cand[0][3] if cand else t_goto - 2.0), t_goto, t_goto + float(r["t_total"])


def phase_spans(r):
    ph = r.get("phases") or []
    out = []
    for i, (name, t) in enumerate(ph):
        t1 = ph[i + 1][1] if i + 1 < len(ph) else float(r["t_total"])
        out.append((name, float(t), float(t1)))
    return out


def qpos_at(T, Q, t):
    i = int(np.searchsorted(T, t))
    if i <= 0:
        return Q[0].copy()
    if i >= len(T):
        return Q[-1].copy()
    f = (t - T[i - 1]) / max(T[i] - T[i - 1], 1e-9)
    a, b = Q[i - 1], Q[i]
    out = a + f * (b - a)
    qa, qb = a[3:7], b[3:7].copy()
    if np.dot(qa, qb) < 0:
        qb = -qb
    qq = qa + f * (qb - qa)
    out[3:7] = qq / np.linalg.norm(qq)
    return out


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def roll_pitch(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    return roll, pitch


def gauss(y, sig):
    if sig < 1:
        return y
    k = np.exp(-0.5 * (np.arange(-3 * sig, 3 * sig + 1) / sig) ** 2); k /= k.sum()
    pad = 3 * int(sig)
    yp = np.pad(y, ((pad, pad),) + ((0, 0),) * (y.ndim - 1), mode="edge")
    if y.ndim == 1:
        return np.convolve(yp, k, mode="valid")
    return np.stack([np.convolve(yp[:, j], k, mode="valid") for j in range(y.shape[1])], axis=1)


# ───────────────────────────── model / feet ─────────────────────────────
def build_model(scene, W, H, fovy):
    import mujoco
    spec = mujoco.MjSpec.from_file(os.path.join(SCENES, scene))
    spec.visual.global_.offwidth = W; spec.visual.global_.offheight = H; spec.visual.global_.fovy = fovy
    spec.visual.quality.offsamples = 8; spec.visual.quality.shadowsize = 8192
    spec.visual.headlight.diffuse = [0.45, 0.45, 0.45]; spec.visual.headlight.ambient = [0.30, 0.30, 0.32]
    for t in spec.textures:
        if t.type == mujoco.mjtTexture.mjTEXTURE_SKYBOX:
            t.builtin = mujoco.mjtBuiltin.mjBUILTIN_GRADIENT; t.rgb1 = [0.25, 0.38, 0.52]; t.rgb2 = [0.02, 0.04, 0.08]
    sun = spec.worldbody.add_light()
    sun.type = mujoco.mjtLightType.mjLIGHT_DIRECTIONAL; sun.pos = [2, -3, 9]; sun.dir = [-0.25, 0.35, -1.0]
    sun.castshadow = True; sun.diffuse = [0.55, 0.55, 0.52]; sun.specular = [0.2, 0.2, 0.2]
    for mat in spec.materials:
        if mat.name == "groundplane":
            mat.reflectance = 0.0   # no mirror ghost of the robot under the robot
    m = spec.compile()
    return m


class Soles:
    """the lowest vertex of each foot's collision mesh in the world (= sole clearance above the floor z = 0)"""
    def __init__(self, m):
        import mujoco
        self.mj = mujoco; self.m = m; self.d = mujoco.MjData(m); self.g = []; self.v = []
        for b in ("left_ankle_roll_link", "right_ankle_roll_link"):
            bid = m.body(b).id
            gs = [g for g in range(m.ngeom) if m.geom_bodyid[g] == bid and m.geom_contype[g] and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH]
            g = gs[0]; mid = m.geom_dataid[g]
            self.g.append(g); self.v.append(m.mesh_vert[m.mesh_vertadr[mid]: m.mesh_vertadr[mid] + m.mesh_vertnum[mid]].astype(np.float64))

    def __call__(self, qpos):
        self.d.qpos[:] = qpos; self.mj.mj_kinematics(self.m, self.d)
        out = []
        for g, v in zip(self.g, self.v):
            R = self.d.geom_xmat[g].reshape(3, 3); p = self.d.geom_xpos[g]
            w = v @ R.T + p
            out.append((float(w[:, 2].min()), w[:, :2].mean(axis=0)))
        return out


# ───────────────────────────── stats ─────────────────────────────
def episodes(mask, t, min_s):
    """[(t_on, t_off)] of runs of True lasting >= min_s"""
    out, on = [], None
    for i, v in enumerate(mask):
        if v and on is None:
            on = i
        elif not v and on is not None:
            if t[i - 1] - t[on] >= min_s:
                out.append((on, i - 1))
            on = None
    if on is not None and t[-1] - t[on] >= min_s:
        out.append((on, len(mask) - 1))
    return out


def stats(R, r, m, windows, lift_cm=1.0, unload_n=30.0):
    T, Q = R["state"][:, 0], R["state"][:, 2:2 + m.nq]
    _, t_goto, _ = trial_times(R, r)
    traj = load_traj(R["dir"], r)
    soles = Soles(m)
    for w in windows:
        a, b = (float(v) for v in w.split(":"))
        i = (T >= t_goto + a) & (T <= t_goto + b)
        t = T[i]; q = Q[i]
        if len(t) < 10:
            print(f"window {w}: no state"); continue
        sole = np.array([[s[0] for s in soles(qq)] for qq in q])            # N x 2 (m)
        fxy = np.array([[s[1] for s in soles(qq)] for qq in q])             # N x 2 x 2
        rp = np.degrees(np.array([roll_pitch(qq[3:7]) for qq in q]))
        yaw = np.array([yaw_of(qq[3:7]) for qq in q])
        print(f"\n=== trial {r['trial']} ({r['result']}), trial time {a:g}-{b:g} s ({len(t)} state rows, {t[-1] - t[0]:.1f} s) ===")
        if traj is not None:
            j = (traj["t"] >= a) & (traj["t"] <= b)
            phs = sorted(set(p for p, k in zip(traj["phase"], j) if k))
            print(f"phases {phs} | cmd mean vx {np.nanmean(traj['cmd_vx'][j]):+.3f} vy {np.nanmean(traj['cmd_vy'][j]):+.3f} wz {np.nanmean(traj['cmd_wz'][j]):+.3f}"
                  f" | measured (truth) mean vx {np.nanmean(traj['ovx'][j]):+.3f} vy {np.nanmean(traj['ovy'][j]):+.3f} wz {np.nanmean(traj['owz'][j]):+.3f}"
                  f" | lateral err {np.nanmean(traj['lat'][j]):+.3f} m (start {traj['lat'][j][0]:+.3f}, end {traj['lat'][j][-1]:+.3f}), heading {np.nanmean(traj['head_deg'][j]):+.2f} deg")
        # pelvis: displacement in the goal frame (x along, y lateral), sway
        dx, dy = q[-1, 0] - q[0, 0], q[-1, 1] - q[0, 1]
        path = float(np.sum(np.hypot(np.diff(q[:, 0]), np.diff(q[:, 1]))))
        # pelvis lateral sway: the body-frame lateral component of the pelvis position minus its 2 s moving average (path curvature out)
        hp = q[:, :2] - gauss(q[:, :2], 25)
        yb = -hp[:, 0] * np.sin(yaw) + hp[:, 1] * np.cos(yaw)
        print(f"pelvis: moved dx {dx * 100:+.1f} cm dy {dy * 100:+.1f} cm (path {path * 100:.0f} cm), yaw change {math.degrees(yaw[-1] - yaw[0]):+.2f} deg | "
              f"lateral sway (2 s high-pass) std {yb.std() * 100:.2f} cm p2p {np.ptp(yb) * 100:.1f} cm | z std {q[:, 2].std() * 1000:.1f} mm")
        print(f"lean: roll mean {rp[:, 0].mean():+.2f} deg (std {rp[:, 0].std():.2f}, p2p {np.ptp(rp[:, 0]):.2f}) | pitch mean {rp[:, 1].mean():+.2f} deg "
              f"(std {rp[:, 1].std():.2f}, p2p {np.ptp(rp[:, 1]):.2f})   [+roll = left side up / leaning right; +pitch = leaning forward]")
        for k, side in enumerate(("L", "R")):
            z = sole[:, k] * 100
            ep = episodes(z > lift_cm, t, 0.06)
            disp = [float(np.linalg.norm(fxy[e1, k] - fxy[e0, k])) * 100 for e0, e1 in ep]
            line = (f"foot {side}: sole clearance max {z.max():.2f} cm, p99 {np.percentile(z, 99):.2f}, median {np.median(z):.2f} (= the loaded stance level) | "
                    f"lifts > {lift_cm:g} cm for >= 0.06 s: {len(ep)}" + (f" (peak {', '.join(f'{z[e0:e1 + 1].max():.1f}' for e0, e1 in ep[:8])} cm; foot moved "
                    f"{', '.join(f'{d:.1f}' for d in disp[:8])} cm)" if ep else "") +
                    f" | foot moved over the window {np.linalg.norm(fxy[-1, k] - fxy[0, k]) * 100:.1f} cm")
            print(line)
            # small lifts (> 0.5 cm above the loaded stance level, any duration >= 0.04 s) and the foot's sliding: its xy path while the
            # sole stays below stance + 0.5 cm (on the floor)
            st_lvl = np.median(z); low = z < st_lvl + 0.5
            ep5 = episodes(~low, t, 0.04)
            v = np.r_[0.0, np.hypot(np.diff(fxy[:, k, 0]), np.diff(fxy[:, k, 1]))] * 100
            print(f"        lifts > stance + 0.5 cm for >= 0.04 s: {len(ep5)}" + (f" (peaks {', '.join(f'{z[e0:e1 + 1].max() - st_lvl:.1f}' for e0, e1 in ep5[:10])} cm "
                  f"above stance)" if ep5 else "") + f" | foot xy path {v.sum():.1f} cm, of it {v[low].sum():.1f} cm with the sole on the floor (sliding / pivoting)")
        if R.get("aux") is not None:
            A = R["aux"]; ia = (A[:, 0] >= t_goto + a) & (A[:, 0] <= t_goto + b); fa = A[ia]
            if len(fa):
                tot = fa[:, 1] + fa[:, 2]; share = fa[:, 1] / np.maximum(tot, 1.0)
                for k, side in enumerate(("L", "R")):
                    f = fa[:, 1 + k]; ep = episodes(f < unload_n, fa[:, 0], 0.06)
                    print(f"force {side}: mean {f.mean():.0f} N, min {f.min():.0f} N, p5 {np.percentile(f, 5):.0f} N | unloaded (< {unload_n:g} N) "
                          f"{np.mean(f < unload_n) * 100:.1f} % of the time, episodes >= 0.06 s: {len(ep)}"
                          + (f" (durations {', '.join(f'{fa[e1, 0] - fa[e0, 0]:.2f}' for e0, e1 in ep[:10])} s)" if ep else ""))
                print(f"load share on the LEFT foot: mean {share.mean() * 100:.0f} %, range {share.min() * 100:.0f}-{share.max() * 100:.0f} %, std {share.std() * 100:.1f} %")
                x = share - share.mean()
                if len(x) > 100:
                    F = np.abs(np.fft.rfft(x * np.hanning(len(x)))); fr = np.fft.rfftfreq(len(x), d=float(np.median(np.diff(fa[:, 0]))))
                    sel = (fr > 0.3) & (fr < 5.0); kmax = np.argmax(F[sel])
                    print(f"   load-share rhythm {fr[sel][kmax]:.2f} Hz (peak / median {F[sel][kmax] / np.median(F[sel]):.1f}); share outside 30-70 %: {np.mean(np.abs(x + share.mean() - 0.5) > 0.2) * 100:.1f} % of the time")
        if R.get("cmd") is not None:
            C = R["cmd"]; ic = (C[:, 0] >= t_goto + a) & (C[:, 0] <= t_goto + b); qc = C[ic, 1:13]
            if len(qc):
                qa = q[:, 7:19]
                tgt_std = np.degrees(qc.std(axis=0)); tgt_p2p = np.degrees(np.ptp(qc, axis=0)); act_std = np.degrees(qa.std(axis=0))
                # gap = target - actual on the common times
                qa_i = np.stack([np.interp(C[ic, 0], t, qa[:, j]) for j in range(12)], axis=1)
                gap = np.degrees((qc - qa_i).mean(axis=0))
                print("leg targets (deg): joint        target std  p2p | actual std | mean(target - actual)")
                for j in range(12):
                    print(f"   {'L' if j < 6 else 'R'} {LEG[j % 6]:<12} {tgt_std[j]:9.2f} {tgt_p2p[j]:5.1f} | {act_std[j]:9.2f}  | {gap[j]:+6.2f}")
                # dominant period of the hip-pitch targets (a stepping rhythm shows as a peak)
                for j, nm in ((1, "L hip_pitch"), (7, "R hip_pitch"), (2, "L hip_roll"), (8, "R hip_roll")):
                    x = qc[:, j] - qc[:, j].mean()
                    if len(x) > 200:
                        F = np.abs(np.fft.rfft(x * np.hanning(len(x)))); fr = np.fft.rfftfreq(len(x), d=float(np.median(np.diff(C[ic, 0]))))
                        sel = (fr > 0.3) & (fr < 5.0); kmax = np.argmax(F[sel])
                        print(f"   {nm} target: strongest rhythm {fr[sel][kmax]:.2f} Hz (amplitude spectrum peak / median {F[sel][kmax] / np.median(F[sel]):.1f})")


# ───────────────────────────── render ─────────────────────────────
def cam_frame(lookat, dist, az, el):
    a, e = math.radians(az), math.radians(el)
    fwd = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
    up = np.array([-math.sin(e) * math.cos(a), -math.sin(e) * math.sin(a), math.cos(e)])
    return lookat - dist * fwd, fwd, up, np.cross(fwd, up)


def needed_dist(points, lookat, az, el, fovy, aspect, margin, top_frac=0.0):
    """the smallest distance that keeps every point inside the frame (NDC margin; top_frac = the share of the frame height kept free at
    the top for the overlay)"""
    ty = math.tan(math.radians(fovy) / 2); tx = ty * aspect
    lim = 1.0 - margin

    def fits(dist):
        pos, fwd, up, right = cam_frame(lookat, dist, az, el)
        v = points - pos; z = v @ fwd
        if np.any(z <= 0.1):
            return False
        ny = (v @ up) / (z * ty)
        return np.all(np.abs(v @ right) / (z * tx) <= lim) and np.all(ny <= lim - 2 * top_frac) and np.all(ny >= -lim)

    lo, hi = 0.5, 60.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if fits(mid):
            hi = mid
        else:
            lo = mid
    return hi


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rec", required=True)
    ap.add_argument("--trial", type=int, required=True)
    ap.add_argument("--out", default=None, help="mp4 path")
    ap.add_argument("--t0", type=float, default=None, help="clip start, trial time (s, 0 = the goto); default = the teleport")
    ap.add_argument("--t1", type=float, default=None, help="clip end, trial time (s); default = the result + --tail-s")
    ap.add_argument("--tail-s", type=float, default=1.5)
    ap.add_argument("--speed", type=float, default=4.0, help="sim s per video s")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--size", default="1920x1080")
    ap.add_argument("--fovy", type=float, default=40.0)
    ap.add_argument("--view", choices=("track", "feet"), default="track")
    ap.add_argument("--az", type=float, default=20.0, help="track: camera azimuth (deg; 0 = looking along +x, the approach direction)")
    ap.add_argument("--el", type=float, default=-32.0, help="track: elevation (deg, negative = looking down)")
    ap.add_argument("--min-dist", type=float, default=3.2, help="track: closest camera distance (m)")
    ap.add_argument("--margin", type=float, default=0.08)
    ap.add_argument("--az-rel", type=float, default=30.0, help="feet: azimuth relative to the robot heading (deg; 0 = from behind, 90 = from its right)")
    ap.add_argument("--feet-el", type=float, default=-12.0)
    ap.add_argument("--feet-dist", type=float, default=2.0)
    ap.add_argument("--feet-z", type=float, default=0.38, help="feet: look-at height (m)")
    ap.add_argument("--feet", action="store_true", help="overlay: sole clearance + foot force per foot")
    ap.add_argument("--trail-s", type=float, default=60.0, help="pelvis trail length (sim s; 0 = none)")
    ap.add_argument("--scene", default=None, help="scene xml in unitree_robots/h1_2 (default: the one in the rig log, else the desk scene)")
    ap.add_argument("--title", default=None)
    ap.add_argument("--crf", type=int, default=18)
    ap.add_argument("--stills", default="")
    ap.add_argument("--stats", default="", help="comma list of trial-time windows a:b -> body-motion numbers, no video")
    a = ap.parse_args()

    os.environ.setdefault("MUJOCO_GL", "egl")
    import mujoco
    from PIL import Image, ImageDraw, ImageFont

    R = load_rec(a.rec)
    r = R["trials"].get(a.trial)
    if r is None:
        raise SystemExit(f"trial {a.trial} not in {a.rec}/trials.jsonl (have {sorted(R['trials'])})")
    scene = a.scene
    if scene is None:
        scene = "scene_comx06_armature_hand790_desk.xml"
        rl = os.path.join(a.rec, "rig.log")
        if os.path.exists(rl):
            mm = re.search(r"robot_scene -> (\S+)", open(rl, errors="replace").read())
            if mm:
                scene = mm.group(1)
    W, H = (int(v) for v in a.size.split("x"))
    m = build_model(scene, W, H, a.fovy)
    meta = R["meta"]; walk = meta.get("walk", r.get("walk")); stop_dist = float(meta.get("stop_dist", 0.25))
    if a.stats:
        stats(R, r, m, a.stats.split(","))
        return 0

    t_tp, t_goto, t_res = trial_times(R, r)
    T, Q = R["state"][:, 0], R["state"][:, 2:2 + m.nq]
    tel = r.get("teleport") or r.get("start")
    # clip start: one state frame after the teleport landed (the robot at its start pose)
    i0 = int(np.searchsorted(T, t_tp - 0.05))
    while i0 < len(T) and np.hypot(Q[i0, 0] - tel[0], Q[i0, 1] - tel[1]) > 0.3:
        i0 += 1
    s0 = (t_goto + a.t0) if a.t0 is not None else float(T[min(i0 + 1, len(T) - 1)])
    s1 = (t_goto + a.t1) if a.t1 is not None else t_res + a.tail_s
    s1 = min(s1, float(T[-1]))
    nfr = int(math.floor((s1 - s0) / a.speed * a.fps)) + 1
    sim_t = s0 + np.arange(nfr) / a.fps * a.speed
    print(f"[clip] trial {a.trial} ({r['result']}, t_total {r['t_total']}): sim {s0:.2f}-{s1:.2f} s = trial {s0 - t_goto:+.2f}..{s1 - t_goto:+.2f} s "
          f"at {a.speed:g}x -> {nfr} frames ({nfr / a.fps:.1f} s at {a.fps} fps), scene {scene}")
    traj = load_traj(a.rec, r)
    spans = phase_spans(r)
    stop_xy = EDGE - np.array([stop_dist + TORSO_FRONT, 0.0])

    # camera path
    aspect = W / H
    if a.view == "track":
        # points to keep framed per frame: the robot over +-1.5 s of sim, the stop mark, the desk's near edge (floor + top)
        desk = np.array([[EDGE[0], -0.6, 0.0], [EDGE[0], 0.6, 0.0], [EDGE[0], -0.6, 1.0], [EDGE[0], 0.6, 1.0],
                         [stop_xy[0] - 0.3, 0.0, 0.0], [stop_xy[0], -0.25, 0.0], [stop_xy[0], 0.25, 0.0]])
        look = np.zeros((nfr, 3)); req = np.zeros(nfr)
        pel = np.array([qpos_at(T, Q, t)[:2] for t in sim_t])
        for k in range(nfr):
            j = (sim_t >= sim_t[k] - 1.5) & (sim_t <= sim_t[k] + 1.5)
            P = pel[j]
            pts = [desk] + [np.array([[p[0] + dx, p[1] + dy, z] for dx in (-0.35, 0.35) for dy in (-0.35, 0.35) for z in (0.0, 1.8)]) for p in P[::max(1, len(P) // 6)]]
            pts = np.concatenate(pts)
            look[k] = [0.5 * (pts[:, 0].min() + pts[:, 0].max()), 0.5 * (pts[:, 1].min() + pts[:, 1].max()), 0.7]
        look = gauss(look, int(0.8 * a.fps))
        for k in range(nfr):
            j = (sim_t >= sim_t[k] - 1.5) & (sim_t <= sim_t[k] + 1.5)
            P = pel[j]
            pts = np.concatenate([desk] + [np.array([[p[0] + dx, p[1] + dy, z] for dx in (-0.35, 0.35) for dy in (-0.35, 0.35) for z in (0.0, 1.8)]) for p in P[::max(1, len(P) // 6)]])
            req[k] = max(a.min_dist, needed_dist(pts, look[k], a.az, a.el, a.fovy, aspect, a.margin, top_frac=0.13))
        win = int(1.0 * a.fps)
        req = np.array([req[max(0, k - win): k + win + 1].max() for k in range(nfr)])
        dist = gauss(req, int(0.6 * a.fps)) * 1.03
        azs = np.full(nfr, a.az); els = np.full(nfr, a.el)
        print(f"[camera] track: az {a.az:g} el {a.el:g}, distance {dist.min():.1f}-{dist.max():.1f} m")
    else:
        pel = np.array([qpos_at(T, Q, t) for t in sim_t])
        xy = gauss(pel[:, :2], int(2.0 * a.fps))
        yw = np.unwrap(np.array([yaw_of(q[3:7]) for q in pel])); yw = gauss(yw, int(3.0 * a.fps))
        look = np.column_stack([xy, np.full(nfr, a.feet_z)])
        azs = np.degrees(yw) + a.az_rel; els = np.full(nfr, a.feet_el); dist = np.full(nfr, a.feet_dist)
        print(f"[camera] feet: az-rel {a.az_rel:g} el {a.feet_el:g} dist {a.feet_dist:g} m, look-at z {a.feet_z:g}")

    # feet numbers for the overlay
    soles = Soles(m) if a.feet else None
    A = R.get("aux")

    renderer = mujoco.Renderer(m, height=H, width=W, max_geom=10000)
    d = mujoco.MjData(m)
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    opt = mujoco.MjvOption()
    eye3 = np.eye(3).flatten()
    c_axis = hex_rgba("#e8e8e8", 0.55); c_goal = hex_rgba("#39d353", 0.95); c_goal2 = hex_rgba("#39d353", 0.35)
    c_pel = hex_rgba("#ff8c1a", 1.0); c_trail = hex_rgba("#ff8c1a", 0.9)
    trail_T = T[(T >= s0) & (T <= s1)]; trail_xy = Q[(T >= s0) & (T <= s1), :2]   # from the clip start (never across the teleport)

    def seg(scn, p0, p1, rad, rgba):
        if scn.ngeom >= scn.maxgeom or np.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 1e-4:
            return
        g = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), eye3, rgba)
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, rad, np.array([p0[0], p0[1], p0[2]]), np.array([p1[0], p1[1], p1[2]]))
        scn.ngeom += 1

    def disc(scn, xy, rad, z, rgba):
        if scn.ngeom >= scn.maxgeom:
            return
        g = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CYLINDER, np.array([rad, 0.0015, 0.0]), np.array([xy[0], xy[1], z]), eye3, rgba)
        scn.ngeom += 1

    def add_geoms(scn, t, qp):
        seg(scn, (stop_xy[0] - 1.5, 0.0, 0.004), (EDGE[0], 0.0, 0.004), 0.006, c_axis)            # the approach axis (goal line)
        seg(scn, (stop_xy[0], -0.20, 0.004), (stop_xy[0], 0.20, 0.004), 0.004, c_goal2)             # cross line through the stop pose
        disc(scn, stop_xy, TOL_XY, 0.005, c_goal)                                                   # tolerance disc (r = TOL_XY)
        seg(scn, (stop_xy[0], 0.0, 0.007), (stop_xy[0] + 0.15, 0.0, 0.007), 0.007, c_goal)         # heading tick (approach heading 0)
        if a.trail_s > 0:
            j = (trail_T >= t - a.trail_s) & (trail_T <= t)
            P = trail_xy[j][::5]
            for p0, p1 in zip(P[:-1], P[1:]):
                if np.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 0.15:   # a jump (teleport / reset) is not a path
                    seg(scn, (p0[0], p0[1], 0.006), (p1[0], p1[1], 0.006), 0.008, c_trail)
        disc(scn, qp[:2], 0.022, 0.008, c_pel)                                                      # the pelvis's floor point

    # overlay
    f_title = ImageFont.truetype(FONT_MB, int(H * 0.024)); f_txt = ImageFont.truetype(FONT_M, int(H * 0.021)); f_small = ImageFont.truetype(FONT_M, int(H * 0.016))
    title = a.title or f"{walk}  homing trial {a.trial}  ->  {r['result']} ({float(r['t_total']):.2f} s)"
    sub = (f"Exam #3 rev 3 re-run, seed {meta.get('seed', 1)}, plan '{meta.get('plan', '?')}', lock-step MuJoCo; balance {meta.get('balance', r.get('balance'))}, "
           f"stop {stop_dist:g} m")
    speed_lbl = "real time" if abs(a.speed - 1) < 1e-6 else f"{a.speed:g}x speed"

    def row_at(t_tr):
        if traj is None or t_tr < traj["t"][0] - 1e-6:
            return None
        i = int(np.searchsorted(traj["t"], t_tr, side="right")) - 1
        return {k: (traj[k][i] if k != "phase" else traj["phase"][i]) for k in traj}

    def phase_at(t_tr):
        if t_tr < 0:
            return "TELEPORT"
        for name, p0, p1 in spans:
            if p0 <= t_tr < p1:
                return name
        return "RESULT"

    def overlay(img, t):
        t_tr = t - t_goto
        rw = row_at(t_tr)
        ph = phase_at(t_tr)
        lines = [(title, f_title, (255, 255, 255)), (sub, f_small, (200, 200, 200))]
        if t_tr < 0:
            lines.append((f"phase  teleported, standing (goto in {-t_tr:4.1f} s)      trial t {t_tr:+7.2f} s   sim t {t:8.2f} s", f_txt, (230, 230, 230)))
        elif ph == "RESULT":
            lines.append((f"phase  {r['result']} at {float(r['t_total']):.2f} s           trial t {t_tr:+7.2f} s   sim t {t:8.2f} s", f_txt, (255, 120, 120) if r["result"] != "ARRIVED" else (160, 240, 160)))
        else:
            lines.append((f"phase  {ph:<10}                      trial t {t_tr:+7.2f} s   sim t {t:8.2f} s", f_txt, (255, 210, 120)))
        if rw is not None and t_tr >= 0:
            held = t_tr > traj["t"][-1] + 0.15   # after the trajectory's last row (the result): the values are held, not live
            hn = f"  [held: last row, t {traj['t'][-1]:.1f} s]" if held else ""
            lines.append((f"cmd    vx {rw['cmd_vx']:+.3f}   vy {rw['cmd_vy']:+.3f}   wz {rw['cmd_wz']:+.3f}      " + (hn or "(m/s, rad/s)"), f_txt, (130, 130, 130) if held else (120, 200, 255)))
            lines.append((f"meas   vx {rw['ovx']:+.3f}   vy {rw['ovy']:+.3f}   wz {rw['owz']:+.3f}      " + (hn or "(sim truth, body frame)"), f_txt, (130, 130, 130) if held else (230, 230, 230)))
            la = rw["lat"]; ok_l = abs(la) < TOL_XY; ok_a = abs(rw["along"]) < TOL_XY; ok_h = abs(rw["head_deg"]) < TOL_YAW_DEG
            lines.append((f"error  along {rw['along']:+.3f} m{' ok' if ok_a else '   '}  lateral {la:+.3f} m{' ok' if ok_l else '   '}  heading {rw['head_deg']:+.2f} deg{' ok' if ok_h else ''}"
                          + ("  [held]" if held else ""), f_txt, (130, 130, 130) if held else (230, 230, 230)))
            lines.append((f"       tolerance {TOL_XY:.2f} m / {TOL_YAW_DEG:g} deg; + lateral = the goal is to the robot's LEFT", f_small, (180, 180, 180)))
        if soles is not None:
            qp = qpos_at(T, Q, t); so = soles(qp)
            fl = fr = float("nan")
            if A is not None:
                ia = int(np.clip(np.searchsorted(A[:, 0], t), 0, len(A) - 1)); fl, fr = A[ia, 1], A[ia, 2]
            lines.append((f"feet   L sole {so[0][0] * 100:+5.1f} cm  {fl:5.0f} N     R sole {so[1][0] * 100:+5.1f} cm  {fr:5.0f} N", f_txt, (255, 230, 150)))
            lines.append(("       sole = lowest foot point above the floor (loaded stance ~ -0.5 cm); N = foot-floor normal force", f_small, (180, 180, 180)))
        pad = int(H * 0.012); x0, y0 = int(W * 0.012), int(H * 0.012)
        hs = [fnt.getbbox("Ag")[3] + int(H * 0.006) for _, fnt, _ in lines]
        wmax = max(fnt.getlength(s) for s, fnt, _ in lines)
        im = Image.fromarray(img).convert("RGBA")
        lay = Image.new("RGBA", im.size, (0, 0, 0, 0)); dr = ImageDraw.Draw(lay)
        dr.rectangle([x0, y0, x0 + wmax + 2 * pad, y0 + sum(hs) + 2 * pad], fill=(0, 0, 0, 165))
        y = y0 + pad
        for (s, fnt, col), h in zip(lines, hs):
            dr.text((x0 + pad, y), s, font=fnt, fill=col + (255,)); y += h
        # phase bar (the clip's span, phases coloured, a cursor)
        bx0, bx1, by = int(W * 0.03), int(W * 0.97), H - int(H * 0.05); bh = int(H * 0.018)
        dr.rectangle([bx0 - 4, by - int(H * 0.03), bx1 + 4, by + bh + int(H * 0.012)], fill=(0, 0, 0, 120))

        def xpix(tt):
            return bx0 + (bx1 - bx0) * (tt - s0) / max(s1 - s0, 1e-6)
        segs = [("TELEPORT", s0 - t_goto, 0.0)] + spans + [("RESULT", float(r["t_total"]), s1 - t_goto)]
        for name, p0, p1 in segs:
            xa, xb = xpix(t_goto + max(p0, s0 - t_goto)), xpix(t_goto + min(p1, s1 - t_goto))
            if xb <= xa:
                continue
            col = PHASE_COL.get(name, "#cccccc") if name != "RESULT" else ("#ff4d4d" if r["result"] != "ARRIVED" else "#39d353")
            rgb = tuple(int(col.lstrip("#")[i:i + 2], 16) for i in (0, 2, 4))
            dr.rectangle([xa, by, xb, by + bh], fill=rgb + (235,))
            if xb - xa > f_small.getlength(name) + 10:
                dr.text((xa + 4, by - int(H * 0.025)), name, font=f_small, fill=(230, 230, 230, 255))
        xc = xpix(t); dr.rectangle([xc - 2, by - 6, xc + 2, by + bh + 6], fill=(255, 255, 255, 255))
        sl = speed_lbl; dr.text((bx1 - f_txt.getlength(sl), by - int(H * 0.075)), sl, font=f_txt, fill=(255, 255, 255, 220))
        return np.asarray(Image.alpha_composite(im, lay).convert("RGB"))

    def render(k):
        t = float(sim_t[k]); qp = qpos_at(T, Q, t)
        d.qpos[:] = qp; mujoco.mj_forward(m, d)
        cam.lookat[:] = look[k]; cam.distance = float(dist[k]); cam.azimuth = float(azs[k]); cam.elevation = float(els[k])
        renderer.update_scene(d, camera=cam, scene_option=opt)
        add_geoms(renderer.scene, t, qp)
        return overlay(renderer.render(), t)

    if a.stills:
        base = os.path.splitext(a.out or os.path.join(a.rec, f"trial{a.trial}"))[0]
        for fr in a.stills.split(","):
            k = min(nfr - 1, int(float(fr) * (nfr - 1)))
            p = f"{base}_still_{float(fr):.2f}.png"; Image.fromarray(render(k)).save(p)
            print(f"[still] frame {k}, sim {sim_t[k]:.2f} s (trial {sim_t[k] - t_goto:+.2f} s) -> {p}")
        renderer.close(); return 0

    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    tmp = a.out + ".part.mp4"
    ff = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(a.fps), "-i", "-",
                           "-c:v", "libx264", "-preset", "medium", "-crf", str(a.crf), "-pix_fmt", "yuv420p", "-movflags", "+faststart", tmp],
                          stdin=subprocess.PIPE)
    t0 = time.time()
    for k in range(nfr):
        ff.stdin.write(render(k).tobytes())
        if k % (a.fps * 10) == 0:
            print(f"[render] {k}/{nfr} ({time.time() - t0:.0f} s)", flush=True)
    ff.stdin.close(); rc = ff.wait(); renderer.close()
    if rc != 0:
        print(f"ffmpeg failed rc={rc}"); return 1
    os.replace(tmp, a.out)
    print(f"[done] {a.out}: {nfr} frames, {nfr / a.fps:.1f} s, rendered in {time.time() - t0:.0f} s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
