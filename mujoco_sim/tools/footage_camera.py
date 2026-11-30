#!/usr/bin/env python3
"""footage_camera.py -- where the footage's camera stands, read off its own footage, so the sim panels of tools/replay_video.py can be
rendered from the SAME viewpoint (real2sim videos, 2026-11-30: "make it so the camera angles of real and sim are the same").

The reference is the floor tape: the red / white octagon the robot walks in (fitted as a regular octagon; 2026-11-30: circumradius
2.20 m, 4.07 m across the flats). The robot's own height gives the metric scale, and its feet give its start pose on the floor.

  median   <footage.mkv> --out cam/<run>        the median of 25 frames over the whole clip = the empty scene (robot and people
                                               move, the tape and the fence do not) -> median.png, tape.png (the red-stripe mask)
  fit      --dir cam/<run>                      a pinhole camera + a regular octagon fitted to the red stripes:
               u = c_u + f x_c / z_c,  v = c_v - f y_c / z_c      (c = the image centre, f in px, no lens distortion)
           unknowns: the eye (x, y, h) in octagon units (circumradius 1, centre 0, an edge facing -y), the optical axis' azimuth, its
           pitch down and roll, f. Cost = robust (soft-L1) pixel distance of every red pixel to the projected polygon + of points on
           the projected polygon to the nearest red pixel (the far edges, faint in the footage, are down-weighted by the robust loss).
           Multi-start over the camera's bearing around the octagon (its 45 deg symmetry), distance and f. -> camera.json, fit.png
  robot    --dir cam/<run> --footage <f> --pix "t:x_feet,y_feet,x_head,y_head;..." --model-height 1.75
           the robot standing at two or more places, its sole contact and head top read BY EYE (full-res px; the automatic silhouette,
           --times, loses the dark torso against the dark banner). Scale (m per octagon unit) = model height / the head height the camera
           model gives; the values must agree (2026-11-30: 2.191 / 2.214 at two depths = the check of the camera model) -> camera.json
  place    --dir cam/<run> --footage <f> --t0 <footage s of replay t0> --feet-pix "t0:x,y" [--heading-deg <deg>] [--scale 2.203]
           the robot's floor pose at the video's start: the soles' midpoint by eye, and its heading in the octagon frame. Default
           (--heading-from side, start_heading): the robot is set down inside the octagon at the side FAR from the camera, squared
           up to that side, looking across the octagon toward the centre -> heading = the inward normal of the side nearest to the
           feet point. Printed next to it: the bearing toward the centre (equal only on the side's midline) and toward the camera
           (the pre-2026-11-30 rule, wrong: the camera is off the line through the centre; 2026-11-30: 18-19 deg to the robot's
           right of the true heading). --heading-deg overrides; --t-fwd a,b (the direction of a forward walk, which a drifting
           policy bends by 10-30 deg) is only a rough check; confirm with `overlay` (the toes) -> "cam_robot_frame"
  overlay  --dir cam/<run> --footage <f> --t <s> --feet-pix x,y --replay <dir> --replay-t <s> --headings -80,-65,-50
           the check: the sim robot outlined over the real one through the fitted camera, one crop per candidate heading
The result, camera.json, gives the camera in the ROBOT's start frame (x forward, y left, z up, origin = the floor under the pelvis):
replay_video.py --cam-json places each sim panel's camera the same way relative to that sim's own robot at t0 (and draws the tape).
"""
import argparse
import json
import math
import os
import subprocess
import sys

import numpy as np

OCT_PHI = math.pi / 8          # vertices at 22.5 + k 45 deg: an edge faces -y (and +x, +y, -x)


def octagon(R=1.0):
    return np.array([[R * math.cos(OCT_PHI + k * math.pi / 4), R * math.sin(OCT_PHI + k * math.pi / 4), 0.0] for k in range(8)])


def rot(az, pitch, roll):
    """camera axes (forward F, right Rt, up U) in the world: the optical axis at azimuth az, pitched DOWN by pitch, rolled by roll
    (+ = the picture turns clockwise)"""
    F = np.array([math.cos(pitch) * math.cos(az), math.cos(pitch) * math.sin(az), -math.sin(pitch)])
    U0 = np.array([math.sin(pitch) * math.cos(az), math.sin(pitch) * math.sin(az), math.cos(pitch)])
    R0 = np.cross(F, U0)
    Rt = math.cos(roll) * R0 - math.sin(roll) * U0
    U = math.sin(roll) * R0 + math.cos(roll) * U0
    return F, Rt, U


def project(P, cam, W, H):
    """world points [n, 3] -> pixels [n, 2] and the depth z_c [n]"""
    eye, az, pitch, roll, f = cam["eye"], cam["az"], cam["pitch"], cam["roll"], cam["f"]
    F, Rt, U = rot(az, pitch, roll)
    v = np.asarray(P) - eye
    zc = v @ F
    return np.stack([W / 2 + f * (v @ Rt) / zc, H / 2 - f * (v @ U) / zc], axis=1), zc


def ray_floor(px, cam, W, H, z=0.0):
    """the floor point (height z) seen at pixel px"""
    F, Rt, U = rot(cam["az"], cam["pitch"], cam["roll"])
    d = cam["f"] * F + (px[0] - W / 2) * Rt - (px[1] - H / 2) * U
    s = (z - cam["eye"][2]) / d[2]
    return cam["eye"] + s * d


def ffmpeg_frame(path, t, scale=None):
    vf = ["-vf", f"scale={scale}"] if scale else []
    raw = subprocess.run(["ffmpeg", "-v", "error", "-ss", f"{t:.3f}", "-i", path, "-frames:v", "1"] + vf +
                         ["-f", "rawvideo", "-pix_fmt", "rgb24", "-"], capture_output=True).stdout
    w, h = (int(x) for x in subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries", "stream=width,height",
                                             "-of", "csv=p=0", path], capture_output=True, text=True).stdout.strip().split(",")[:2])
    return np.frombuffer(raw, np.uint8).reshape(h, w, 3)


def duration(path):
    return float(subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", path],
                                capture_output=True, text=True).stdout)


def tape_mask(img, y_min):
    """the red stripes: clearly redder than grey (r - (g + b) / 2 > 14) and not dark, below the far wall (y > y_min)"""
    a = img.astype(int)
    r, g, b = a[..., 0], a[..., 1], a[..., 2]
    m = (r - (g + b) / 2 > 14) & (r > 80)
    m[:y_min] = False
    return m


def cmd_median(a):
    from PIL import Image
    os.makedirs(a.out, exist_ok=True)
    dur = duration(a.footage)
    fr = [ffmpeg_frame(a.footage, t) for t in np.linspace(2.0, dur - 2.0, a.n)]
    med = np.median(np.stack(fr), axis=0).astype(np.uint8)
    Image.fromarray(med).save(os.path.join(a.out, "median.png"))
    m = tape_mask(med, a.y_min)
    Image.fromarray((m * 255).astype(np.uint8)).save(os.path.join(a.out, "tape.png"))
    json.dump({"footage": os.path.abspath(a.footage), "W": med.shape[1], "H": med.shape[0], "y_min": a.y_min, "n_frames": a.n},
              open(os.path.join(a.out, "camera.json"), "w"), indent=1)
    print(f"median of {a.n} frames -> {a.out}/median.png; red-stripe pixels {int(m.sum())} -> tape.png")


def seg_dist(Pp, A, B):
    """distance of points Pp [n, 2] to the segments A[k] -> B[k] [m, 2]: [n, m]"""
    AB = B - A
    L2 = np.maximum((AB ** 2).sum(1), 1e-9)
    t = np.clip(((Pp[:, None, :] - A[None]) * AB[None]).sum(2) / L2[None], 0.0, 1.0)
    C = A[None] + t[..., None] * AB[None]
    return np.sqrt(((Pp[:, None, :] - C) ** 2).sum(2))


def unpack(x):
    return {"eye": np.array(x[0:3]), "az": x[3], "pitch": x[4], "roll": x[5], "f": x[6]}


def cmd_fit(a):
    from PIL import Image, ImageDraw
    from scipy.optimize import least_squares
    from scipy.spatial import cKDTree
    C = json.load(open(os.path.join(a.dir, "camera.json")))
    W, H = C["W"], C["H"]
    m = np.asarray(Image.open(os.path.join(a.dir, "tape.png"))) > 0
    ys, xs = np.nonzero(m)
    pts = np.stack([xs, ys], 1).astype(float)
    rng = np.random.default_rng(0)
    sub = pts[rng.choice(len(pts), min(len(pts), 1200), replace=False)]
    tree = cKDTree(pts)
    V = octagon()
    E0, E1 = V, np.roll(V, -1, axis=0)
    tt = np.linspace(0.0, 1.0, 30)
    S = (E0[:, None, :] * (1 - tt)[None, :, None] + E1[:, None, :] * tt[None, :, None]).reshape(-1, 3)    # points along the edges

    def res(x):
        cam = unpack(x)
        pv, zv = project(V, cam, W, H)
        if np.any(zv <= 0.05):
            return np.full(len(sub) + len(S), 1e3)
        d_fwd = seg_dist(sub, pv, np.roll(pv, -1, axis=0)).min(1)
        ps, zs = project(S, cam, W, H)
        inside = (ps[:, 0] >= 0) & (ps[:, 0] < W) & (ps[:, 1] >= C["y_min"]) & (ps[:, 1] < H)
        d_rev = np.where(inside, tree.query(ps)[0], 0.0)
        return np.concatenate([d_fwd, 0.5 * d_rev])

    best = None
    for brg in np.radians(np.arange(-90.0 - 22.5, -90.0 + 22.6, 7.5)):       # the camera's bearing from the centre (45 deg symmetry)
        for dist in (2.0, 3.0, 4.5):
            for hh in (0.5, 0.9):
                for f in (1100.0, 1500.0, 2000.0):
                    eye = [dist * math.cos(brg), dist * math.sin(brg), hh]
                    az = math.atan2(-eye[1], -eye[0])
                    pitch = math.atan2(hh, dist) * 0.8
                    x0 = np.array(eye + [az, pitch, 0.0, f])
                    try:
                        r = least_squares(res, x0, loss="soft_l1", f_scale=4.0, max_nfev=300, x_scale=[0.5, 0.5, 0.2, 0.1, 0.05, 0.02, 200])
                    except Exception:
                        continue
                    if best is None or r.cost < best.cost:
                        best = r
    cam = unpack(best.x)
    d_fwd = seg_dist(pts, *(lambda p: (p, np.roll(p, -1, axis=0)))(project(V, cam, W, H)[0])).min(1)
    fovy = math.degrees(2 * math.atan(H / 2 / cam["f"]))
    print(f"fit: cost {best.cost:.1f}; red pixels to the polygon: median {np.median(d_fwd):.1f} px, p90 {np.percentile(d_fwd, 90):.1f} px")
    print(f"camera (octagon units): eye {np.round(cam['eye'], 3)}, azimuth {math.degrees(cam['az']):.1f} deg, pitch down "
          f"{math.degrees(cam['pitch']):.2f}, roll {math.degrees(cam['roll']):.2f}, f {cam['f']:.0f} px = vertical fov {fovy:.1f} deg")
    C["fit"] = {"eye_u": cam["eye"].tolist(), "az": cam["az"], "pitch": cam["pitch"], "roll": cam["roll"], "f": cam["f"], "fovy": fovy,
                "res_median_px": float(np.median(d_fwd)), "res_p90_px": float(np.percentile(d_fwd, 90))}
    json.dump(C, open(os.path.join(a.dir, "camera.json"), "w"), indent=1)
    im = Image.open(os.path.join(a.dir, "median.png")).convert("RGB")
    dr = ImageDraw.Draw(im)
    pv = project(np.vstack([V, V[:1]]), cam, W, H)[0]
    dr.line([tuple(p) for p in pv], fill=(0, 255, 255), width=3)
    for k in range(-2, 3):                                             # a 0.5-unit floor grid around the octagon (the floor plane check)
        for g in ((np.array([k * 0.5, -1.5, 0]), np.array([k * 0.5, 1.5, 0])), (np.array([-1.5, k * 0.5, 0]), np.array([1.5, k * 0.5, 0]))):
            q = project(np.array([g[0] + (g[1] - g[0]) * s for s in np.linspace(0, 1, 20)]), cam, W, H)[0]
            dr.line([tuple(p) for p in q], fill=(255, 220, 0), width=1)
    im.save(os.path.join(a.dir, "fit.png"))
    print(f"-> {a.dir}/fit.png (cyan = the fitted octagon, yellow = a 0.5-unit floor grid)")


def robot_blob(img, med, y_min=0, near=None, radius=260):
    """the robot's silhouette: dark pixels that differ from the median frame, the largest connected blob -> (mask, top, bottom, x_bottom);
    near = (x, y): only blobs whose lowest point lies within radius px of it (a person elsewhere in the picture is ignored)"""
    import cv2
    a_ = img.astype(int)
    g = a_.mean(2)
    neutral = (a_.max(2) - a_.min(2)) < 28                              # the robot is black / dark grey; a person's jeans or jumper are not
    m = ((np.abs(a_ - med.astype(int)).max(2) > 45) & (g < 95) & neutral).astype(np.uint8)
    m[:y_min] = 0
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    if n < 2:
        return None
    ok = [k for k in range(1, n) if st[k, cv2.CC_STAT_AREA] > 1500]
    if near is not None:
        ok = [k for k in ok if math.hypot(st[k, cv2.CC_STAT_LEFT] + st[k, cv2.CC_STAT_WIDTH] / 2 - near[0],
                                          st[k, cv2.CC_STAT_TOP] + st[k, cv2.CC_STAT_HEIGHT] - near[1]) < radius]
    if not ok:
        return None
    k = max(ok, key=lambda k: st[k, cv2.CC_STAT_AREA])
    blob = lab == k
    ys, xs = np.nonzero(blob)
    top, bot = int(ys.min()), int(ys.max())
    xb = float(xs[ys >= bot - 12].mean())
    return blob, top, bot, xb


def cmd_robot(a):
    from PIL import Image, ImageDraw
    C = json.load(open(os.path.join(a.dir, "camera.json")))
    W, H = C["W"], C["H"]
    fit = C["fit"]
    cam = {"eye": np.array(fit["eye_u"]), "az": fit["az"], "pitch": fit["pitch"], "roll": fit["roll"], "f": fit["f"]}
    med = np.asarray(Image.open(os.path.join(a.dir, "median.png")).convert("RGB"))
    out = []
    items = []
    if a.pix:                                                           # read by eye: "t:x_feet,y_feet,x_head,y_head;..."
        for it in a.pix.split(";"):
            t, v = it.split(":")
            xb, bot, xt, top = (float(x) for x in v.split(","))
            items.append((float(t), None, top, bot, xb, xt))
    else:
        for t in (float(x) for x in a.times.split(",")):
            img = ffmpeg_frame(a.footage, t)
            b = robot_blob(img, med)
            if b is None:
                print(f"t {t}: no robot blob"); continue
            blob, top, bot, xb = b
            items.append((t, blob, top, bot, xb, float(np.nonzero(blob[top])[0].mean())))
    for t, blob, top, bot, xb, xt in items:
        img = ffmpeg_frame(a.footage, t)
        foot = ray_floor((xb, bot), cam, W, H)
        # the head: the ray through the top pixel meets the vertical line above the feet point (closest approach)
        F, Rt, U = rot(cam["az"], cam["pitch"], cam["roll"])
        d = cam["f"] * F + (xt - W / 2) * Rt - (top - H / 2) * U
        d /= np.linalg.norm(d)
        # minimise |eye + s d - (foot + z e_z)| over s, z
        A = np.array([[d @ d, -d[2]], [-d[2], 1.0]]); bvec = np.array([d @ (foot - cam["eye"]), -(foot - cam["eye"])[2]])
        s, z = np.linalg.solve(A, bvec)
        scale = a.model_height / z
        out.append({"t": t, "top": top, "bottom": bot, "x_bottom": xb, "foot_u": foot[:2].tolist(), "head_u": float(z), "scale_m_per_u": float(scale)})
        print(f"t {t:7.2f}: silhouette rows {top}..{bot}, feet x {xb:.0f} -> floor ({foot[0]:+.3f}, {foot[1]:+.3f}) u, head {z:.3f} u "
              f"-> scale {scale:.3f} m/u (octagon circumradius {scale:.2f} m, across the flats {2 * scale * math.cos(math.pi / 8):.2f} m)")
        im = Image.fromarray(img).convert("RGB"); dr = ImageDraw.Draw(im)
        if blob is not None:
            ov = np.zeros_like(img); ov[blob] = (255, 0, 255)
            im = Image.blend(im, Image.fromarray(ov), 0.35); dr = ImageDraw.Draw(im)
        dr.line([(xb - 30, bot), (xb + 30, bot)], fill=(0, 255, 0), width=3); dr.line([(xt - 30, top), (xt + 30, top)], fill=(0, 255, 0), width=3)
        im.save(os.path.join(a.dir, f"robot_{t:.2f}.png"))
    if out:
        sc = [o["scale_m_per_u"] for o in out]
        C["robot_scale"] = {"model_height_m": a.model_height, "samples": out, "scale_m_per_u": float(np.median(sc)),
                            "spread": [float(min(sc)), float(max(sc))]}
        json.dump(C, open(os.path.join(a.dir, "camera.json"), "w"), indent=1)
        print(f"scale (median of {len(sc)}): {np.median(sc):.3f} m per octagon unit (spread {min(sc):.3f} .. {max(sc):.3f})")


def cmd_overlay(a):
    """the check of camera + scale + heading: the sim robot (its pose from a replay at --replay-t) put on the REAL robot's feet point
    (--feet-pix, read by eye at footage time --t) with each candidate heading (deg, octagon frame) and rendered through the fitted
    camera; its outline (magenta) drawn over the footage frame, one crop per heading side by side -> overlay.png. Right camera and
    scale: head and feet of the outline sit on the real robot's; right heading: shoulders / feet turned like the real ones."""
    os.environ.setdefault("MUJOCO_GL", "egl")
    import cv2
    import mujoco
    from PIL import Image, ImageDraw
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import replay_align as ra
    from homing_video_render import robot_xml_with_hands
    C = json.load(open(os.path.join(a.dir, "camera.json")))
    W, H = C["W"], C["H"]
    fit = C["fit"]
    sc = a.scale or C["robot_scale"]["scale_m_per_u"]
    cam = {"eye": np.array(fit["eye_u"]), "az": fit["az"], "pitch": fit["pitch"], "roll": fit["roll"], "f": fit["f"]}
    img = ffmpeg_frame(a.footage, a.t)
    foot = ray_floor(tuple(float(v) for v in a.feet_pix.split(",")), cam, W, H)[:2] * sc
    spec = mujoco.MjSpec.from_string(robot_xml_with_hands())
    spec.visual.global_.offwidth = W; spec.visual.global_.offheight = H
    spec.worldbody.add_camera(name="c", pos=[0, 0, 0])
    m = spec.compile(); d = mujoco.MjData(m)
    rep = ra.load_replay(a.replay); t, Q, _ = ra.load_state(rep)
    q = ra.qpos_at(t, Q, a.replay_t)
    F, Rt, U = rot(cam["az"], cam["pitch"], cam["roll"])
    quat = np.zeros(4); mujoco.mju_mat2Quat(quat, np.stack([Rt, U, -F], axis=1).flatten())
    cid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "c")
    m.cam_pos[cid] = cam["eye"] * sc; m.cam_quat[cid] = quat; m.cam_fovy[cid] = fit["fovy"]
    r = mujoco.Renderer(m, height=H, width=W)
    yaw0 = ra.yaw_of(q[3:7])
    feet_b = [i for i in range(m.nbody) if "ankle_roll" in (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, i) or "")]
    tiles = []
    for hdeg in (float(x) for x in a.headings.split(",")):
        dq = math.radians(hdeg) - yaw0
        w1, z1 = math.cos(dq / 2), math.sin(dq / 2)
        w2, x2, y2, z2 = q[3:7]
        qq = q.copy()
        qq[3:7] = [w1 * w2 - z1 * z2, w1 * x2 - z1 * y2, w1 * y2 + z1 * x2, w1 * z2 + z1 * w2]       # yaw replaced, roll / pitch kept
        d.qpos[:len(qq)] = qq; d.qpos[0:2] = 0.0; mujoco.mj_forward(m, d)
        d.qpos[0:2] = foot - d.xpos[feet_b].mean(0)[:2]; mujoco.mj_forward(m, d)      # the soles' midpoint on the real feet point
        r.enable_segmentation_rendering(); r.update_scene(d, camera=cid); sil = r.render()[:, :, 0] > 0; r.disable_segmentation_rendering()
        edge = cv2.dilate(cv2.Canny((sil * 255).astype(np.uint8), 50, 150), np.ones((3, 3), np.uint8)) > 0
        im = img.copy(); im[edge] = (255, 0, 255)
        ys, xs = np.nonzero(sil)
        hh = int((ys.max() - ys.min()) * 1.25); cx, cy = int(xs.mean()), int((ys.max() + ys.min()) / 2)
        tile = Image.fromarray(im).crop((cx - hh // 3, cy - hh // 2, cx + hh // 3, cy + hh // 2)).resize((300, 450))
        ImageDraw.Draw(tile).text((4, 4), f"heading {hdeg:+.0f} deg", fill=(255, 255, 0))
        tiles.append(tile)
    r.close()
    sheet = Image.new("RGB", (300 * len(tiles), 450))
    for i, tl in enumerate(tiles):
        sheet.paste(tl, (300 * i, 0))
    out = os.path.join(a.dir, f"overlay_{a.t:.1f}.png")
    sheet.save(out)
    print(f"feet {a.feet_pix} px -> floor ({foot[0]:+.3f}, {foot[1]:+.3f}) m; {len(tiles)} headings -> {out}")


def wrap_pi(x):
    return (x + math.pi) % (2 * math.pi) - math.pi


def start_heading(p0, eye):
    """the robot's start heading (rad, octagon frame) from where it stands, p0 = the soles' midpoint in octagon units. The robot is
    set down at the side far from the camera, squared up to it, looking across the octagon: heading = the side's INWARD normal.
    The side midpoints lie at OCT_PHI + pi/8 + k pi/4 (= k 45 deg); with b = the robot's bearing from the centre:
        side = OCT_PHI + pi/8 + round((b - OCT_PHI - pi/8) / (pi/4)) pi/4,    heading = side + pi
    Also returned: toward the centre (b + pi; = the normal only on the side's midline), toward the camera (the old rule) and how far
    inside that side the robot stands (inradius cos(pi/8) minus p0 along the side's outward normal, octagon units)."""
    b = math.atan2(p0[1], p0[0])
    k0 = OCT_PHI + math.pi / 8
    side = k0 + round((b - k0) / (math.pi / 4)) * math.pi / 4
    return {"side": wrap_pi(side + math.pi), "centre": wrap_pi(b + math.pi),
            "camera": math.atan2(eye[1] - p0[1], eye[0] - p0[0]),
            "inset_u": math.cos(math.pi / 8) - (p0[0] * math.cos(side) + p0[1] * math.sin(side))}


def cmd_place(a):
    """the robot's start pose on the floor and its heading; writes the camera in the robot's start frame (metres)"""
    from PIL import Image
    C = json.load(open(os.path.join(a.dir, "camera.json")))
    W, H = C["W"], C["H"]
    fit = C["fit"]
    cam = {"eye": np.array(fit["eye_u"]), "az": fit["az"], "pitch": fit["pitch"], "roll": fit["roll"], "f": fit["f"]}
    med = np.asarray(Image.open(os.path.join(a.dir, "median.png")).convert("RGB"))
    sc = a.scale or C["robot_scale"]["scale_m_per_u"]

    manual = {float(k): (float(x), float(y)) for k, x, y in (it.replace(":", ",").split(",") for it in a.feet_pix.split(";") if it)}

    def feet(t):
        if t in manual:                                                  # the feet point read by eye (pixel)
            return ray_floor(manual[t], cam, W, H)[:2]
        vals = []
        for dt in (-0.2, -0.1, 0.0, 0.1, 0.2):                         # five frames around t: the feet point's median
            b = robot_blob(ffmpeg_frame(a.footage, t + dt), med)
            if b is not None:
                vals.append(ray_floor((b[3], b[2]), cam, W, H)[:2])
        return np.median(np.array(vals), axis=0)

    p0 = feet(a.t0)
    sh = start_heading(p0, cam["eye"])
    dd = lambda x, y: math.degrees(wrap_pi(x - y))                        # deg from y to x, + = turned to the robot's left
    print(f"start heading (octagon frame, deg): side normal {math.degrees(sh['side']):+.1f} (the robot {sh['inset_u'] * sc:.2f} m inside "
          f"that side); toward the centre {math.degrees(sh['centre']):+.1f} ({dd(sh['centre'], sh['side']):+.1f} from the normal); "
          f"toward the camera {math.degrees(sh['camera']):+.1f} ({dd(sh['camera'], sh['side']):+.1f})")
    if a.heading_deg is not None:
        hd, rule = math.radians(a.heading_deg), "--heading-deg"
    elif a.t_fwd:
        ta, tb = (float(x) for x in a.t_fwd.split(","))
        pa, pb = feet(ta), feet(tb)
        hd, rule = math.atan2(pb[1] - pa[1], pb[0] - pa[0]), "--t-fwd"
        print(f"heading from the feet point {ta} -> {tb} s: ({pa[0]:+.3f}, {pa[1]:+.3f}) -> ({pb[0]:+.3f}, {pb[1]:+.3f}) u = "
              f"{np.linalg.norm(pb - pa) * sc:.2f} m at {math.degrees(hd):+.1f} deg")
    else:
        hd, rule = sh[a.heading_from], a.heading_from
    hd += math.radians(a.heading_trim)
    prev = C.get("robot0", {}).get("heading_deg_world")
    if prev is not None:
        print(f"heading {math.degrees(hd):+.1f} deg ({rule}) replaces {prev:+.1f}: {dd(hd, math.radians(prev)):+.1f} deg")
    # the camera in the robot's start frame: x = the heading, y = left, z = up; origin = the feet point (metres)
    c, s = math.cos(hd), math.sin(hd)
    Rz = np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])             # world -> robot frame
    eye_r = Rz @ ((cam["eye"] - np.array([p0[0], p0[1], 0.0])) * sc)
    F, Rt, U = rot(cam["az"], cam["pitch"], cam["roll"])
    oct_r = [(Rz @ ((v - np.array([p0[0], p0[1], 0.0])) * sc)).tolist() for v in octagon()]
    C["robot0"] = {"t0_footage": a.t0, "feet_u": p0.tolist(), "heading_deg_world": math.degrees(hd), "heading_rule": rule,
                   "heading_trim_deg": a.heading_trim, "side_normal_deg": math.degrees(sh["side"]),
                   "toward_centre_deg": math.degrees(sh["centre"]), "toward_camera_deg": math.degrees(sh["camera"]),
                   "previous_heading_deg": prev, "scale_m_per_u": sc}
    C["cam_robot_frame"] = {"eye": eye_r.tolist(), "forward": (Rz @ F).tolist(), "right": (Rz @ Rt).tolist(), "up": (Rz @ U).tolist(),
                            "fovy": fit["fovy"], "W": W, "H": H, "octagon": oct_r,
                            "note": "metres, robot start frame (x forward, y left, z up, origin = the floor under the robot at t0)"}
    json.dump(C, open(os.path.join(a.dir, "camera.json"), "w"), indent=1)
    print(f"robot at t0 {a.t0} s: floor ({p0[0]:+.3f}, {p0[1]:+.3f}) u, heading {math.degrees(hd):+.1f} deg (world); camera in the robot "
          f"frame: eye {np.round(eye_r, 2)} m ({np.hypot(eye_r[0], eye_r[1]):.2f} m away, {eye_r[2]:.2f} m up), fovy {fit['fovy']:.1f} deg")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sp = ap.add_subparsers(dest="cmd", required=True)
    s = sp.add_parser("median"); s.add_argument("footage"); s.add_argument("--out", required=True); s.add_argument("--n", type=int, default=25)
    s.add_argument("--y-min", type=int, default=480, help="ignore red above this row (the far wall: decorations, the extinguisher)")
    s = sp.add_parser("fit"); s.add_argument("--dir", required=True)
    s = sp.add_parser("robot"); s.add_argument("--dir", required=True); s.add_argument("--footage", required=True); s.add_argument("--times", default="")
    s.add_argument("--pix", default="", help='by eye instead of the silhouette: "t:x_feet,y_feet,x_head,y_head;..." (footage px)')
    s.add_argument("--model-height", type=float, default=1.70, help="the robot's head top above the floor in its stand (m; the sim model's)")
    s = sp.add_parser("place"); s.add_argument("--dir", required=True); s.add_argument("--footage", required=True); s.add_argument("--t0", type=float, required=True)
    s.add_argument("--t-fwd", default="", help="a,b: footage times before / after a forward block (the heading)")
    s.add_argument("--heading-deg", type=float, default=None, help="the heading in the octagon frame (overrides the rule)")
    s.add_argument("--heading-from", default="side", choices=("side", "centre"),
                   help="side (default): the inward normal of the nearest octagon side; centre: the bearing toward the centre")
    s.add_argument("--heading-trim", type=float, default=0.0, help="deg added to the heading (a check by overlay)")
    s.add_argument("--scale", type=float, default=0.0)
    s.add_argument("--feet-pix", default="", help='"t:x,y;..." the feet point read by eye at these footage times (else the silhouette)')
    s = sp.add_parser("overlay"); s.add_argument("--dir", required=True); s.add_argument("--footage", required=True)
    s.add_argument("--t", type=float, required=True, help="footage time of a frame where the robot stands still")
    s.add_argument("--feet-pix", required=True, help="x,y: the midpoint of the robot's soles in that frame (by eye)")
    s.add_argument("--replay", required=True, help="a replay dir of the run (the sim's stand pose)"); s.add_argument("--replay-t", type=float, required=True)
    s.add_argument("--headings", required=True, help="candidate headings, deg in the octagon frame (comma list)")
    s.add_argument("--scale", type=float, default=0.0)
    a = ap.parse_args()
    {"overlay": cmd_overlay, "median": cmd_median, "fit": cmd_fit, "robot": cmd_robot, "place": cmd_place}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
