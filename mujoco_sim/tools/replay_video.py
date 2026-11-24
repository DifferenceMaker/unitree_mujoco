#!/usr/bin/env python3
"""replay_video.py label=<replay dir> label=<replay dir> [label=<dir>] --out video.mp4 -- side-by-side MuJoCo replays of ONE robot run
under different sim settings, with the real robot's measured lean in the chart (real2sim, 2026-11-24).

Input: replay dirs of tools/replay_run.sh ... --record (state.bin / state.json = the sim's ground-truth base pose + 27 joints at 50 Hz
of sim time; rows.csv; rig.log; replay_plan.json), all of the SAME robot run (the first dir's plan is the reference).
Frame (default 1920x1080):
  top     one panel per replay: the H1-2 rendered KINEMATICALLY from state.bin (MuJoCo offscreen, contacts / gravity off), the camera
          tracking the pelvis from behind and a little to the right (--az-off) along the robot's smoothed heading; a white plumb line and
          the pelvis z-axis in the panel colour drawn from the pelvis (their angle = the true lean, unmagnified), and a roll gauge with
          a x10 needle: this sim's 1 s mean (panel colour) vs the robot's last 1 Hz sample (black)
  middle  t (s since the policy switch), the command vx / vy / wz and its phase
  bottom  ROLL and PITCH strips over the whole window (tools/replay_figure.py's draw_lean: robot 1 Hz samples in black = the reference,
          each sim in its panel colour, walking commands shaded), a moving cursor; right of the cursor faded
Time base and baselines = tools/replay_gap.py's (tools/replay_align.py): t = 0 at the policy switch, each side relative to its own
balance stand. The robot appears ONLY as its measured lean: there is no robot-side kinematic recording yet (caption says so).

  MUJOCO_GL=egl ~/miniconda3/envs/tv/bin/python tools/replay_video.py \
      "sim, perfect encoders=logs/replay/vid_lm7s_enc02_zero" "sim, ankle gap P6=logs/replay/vid_lm7s_enc02_P6" \
      --speed 2 --out logs/replay/video/lm7s_enc02_full_2x.mp4
  ... --auto-window 30 --speed 1         the 30 s (walking >= half of it) where the first two sims differ most in roll (1 s means)
  ... --t0 85 --t1 115                   a fixed window;  --stills 90,100  PNG frames at these replay times instead of a video
"""
import argparse
import math
import os
import subprocess
import sys
import time

os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import replay_align as ra  # noqa: E402
import replay_figure as rf  # noqa: E402

FONT = "/usr/share/fonts/truetype/noto/NotoSans-Regular.ttf"
FONT_B = "/usr/share/fonts/truetype/noto/NotoSans-Bold.ttf"
FONT_M = "/usr/share/fonts/truetype/noto/NotoSansMono-Regular.ttf"
SCENE = """
<mujoco model="replay_video">
  <option timestep="0.002"><flag contact="disable" gravity="disable"/></option>
  <statistic center="0 0 0.9" extent="2.2"/>
  <visual>
    <headlight diffuse="0.48 0.48 0.48" ambient="0.32 0.32 0.34" specular="0.12 0.12 0.12"/>
    <rgba haze="0.15 0.25 0.35 1"/>
    <global offwidth="{w}" offheight="{h}" fovy="{fovy}"/>
    <quality shadowsize="8192" offsamples="4"/>
    <map shadowclip="5" znear="0.02" zfar="60" haze="0.5"/>
  </visual>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.25 0.38 0.52" rgb2="0.02 0.04 0.08" width="512" height="3072"/>
    <texture type="2d" name="groundplane" builtin="checker" mark="edge" rgb1="0.2 0.3 0.4" rgb2="0.1 0.2 0.3" markrgb="0.8 0.8 0.8" width="300" height="300"/>
    <material name="groundplane" texture="groundplane" texuniform="true" texrepeat="2 2" reflectance="0.15"/>
  </asset>
  <worldbody>
    <!-- pos = 5 m up the light's axis from the robot (the robot's xy is added per frame): the shadow box is centred on the robot;
         off-centre, its border shows as speckle on the floor -->
    <light name="sun" pos="1.25 -1.75 5" dir="-0.25 0.35 -1" directional="true" castshadow="true" diffuse="0.62 0.62 0.60" specular="0.2 0.2 0.2"/>
    <geom name="floor" size="0 0 0.05" type="plane" material="groundplane"/>
  </worldbody>
</mujoco>
"""


def hex_rgb(h):
    h = h.lstrip("#")
    return tuple(int(h[i:i + 2], 16) for i in (0, 2, 4))


def gauss_smooth(y, sigma_n):
    """centred Gaussian smoothing (edges held), sigma in samples -- the camera path, offline so no lag"""
    if sigma_n < 1:
        return y.copy()
    k = np.arange(-int(3 * sigma_n), int(3 * sigma_n) + 1)
    w = np.exp(-0.5 * (k / sigma_n) ** 2); w /= w.sum()
    p = np.pad(y, (len(k) // 2, len(k) // 2), mode="edge")
    return np.convolve(p, w, mode="valid")


def build_model(w, h, fovy):
    import mujoco
    try:
        from homing_video_render import robot_xml_with_hands, ROBOT_XML   # the hand790 plant + the Inspire hand meshes (visual)
        child = mujoco.MjSpec.from_string(robot_xml_with_hands())
    except Exception as e:  # noqa: BLE001
        print(f"[model] no hand meshes ({e}); the plain robot")
        from homing_video_render import ROBOT_XML
        child = mujoco.MjSpec.from_file(ROBOT_XML)
    spec = mujoco.MjSpec.from_string(SCENE.format(w=w, h=h, fovy=fovy))
    spec.attach(child, frame=spec.worldbody.add_frame(), prefix="r_")
    m = spec.compile()
    j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "r_floating_base_joint")
    return m, int(m.jnt_qposadr[j]), int(m.nq)


def quat_R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


class Cam:
    """MuJoCo's free camera (mjv_updateCamera): forward = (cos el cos az, cos el sin az, sin el), up = (-sin el cos az, -sin el sin az,
    cos el), eye = lookat - distance * forward; fovy is the vertical field of view -> the pinhole projection of a world point"""

    def __init__(self, lookat, dist, az, el, fovy, w, h):
        a, e = math.radians(az), math.radians(el)
        self.f = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
        self.u = np.array([-math.sin(e) * math.cos(a), -math.sin(e) * math.sin(a), math.cos(e)])
        self.r = np.cross(self.f, self.u)
        self.eye = np.asarray(lookat) - dist * self.f
        self.k = (h / 2) / math.tan(math.radians(fovy) / 2)
        self.w, self.h = w, h

    def px(self, p):
        v = np.asarray(p) - self.eye
        z = float(v @ self.f)
        return (self.w / 2 + self.k * float(v @ self.r) / z, self.h / 2 - self.k * float(v @ self.u) / z)


def pick_window(reps, span, min_moving=0.3, step=0.5):
    """the span-s window (at least min_moving of it under a walking command) holding the most roll DISAGREEMENT between the sims while
    walking: score = the integral over its walking samples of the mean pairwise |roll_a - roll_b| of the 1 s means (deg s); among the
    windows within 2 % of the best, the one whose disagreement centroid sits nearest its middle (the cut opens before the walk)"""
    T = min(float(r["sim_t"][-1]) for r in reps)
    dt = 0.1
    tg = np.arange(0.0, T, dt)
    R = [np.interp(tg, r["sim_t"], r["sim_roll1"]) for r in reps]
    mov = np.array([ra.cmd_at(reps[0]["segs"], t)[3] not in ("stand", "balance") for t in tg])
    d = np.zeros_like(tg); n = 0
    for i in range(len(R)):
        for j in range(i + 1, len(R)):
            d += np.abs(R[i] - R[j]); n += 1
    d = d / max(n, 1) * mov
    cand = []
    for a0 in np.arange(0.0, max(T - span, 0.0) + 1e-9, step):
        sel = (tg >= a0) & (tg < a0 + span)
        if (sel & mov).sum() < min_moving * sel.sum():
            continue
        w = d[sel]
        cen = float((tg[sel] * w).sum() / w.sum()) if w.sum() > 0 else a0 + span / 2
        cand.append((float(w.sum() * dt), float(a0), abs(cen - (a0 + span / 2)), float(w.sum() / max((sel & mov).sum(), 1))))
    if not cand:
        raise SystemExit(f"no {span} s window is walking for {min_moving:.0%} of it")
    best = max(c[0] for c in cand)
    sc, a0, _, mean_d = min((c for c in cand if c[0] >= 0.98 * best), key=lambda c: c[2])
    return a0, a0 + span, sc, mean_d


def make_chart(reps, labels, t0, t1, W, Hc, dpi=100):
    """the chart band as two RGB images (full, future-faded) + pixel maps: x(t), y_roll(v), y_pitch(v), the axes' pixel boxes"""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig = plt.figure(figsize=(W / dpi, Hc / dpi), dpi=dpi, facecolor=rf.SURFACE)
    top_leg, top_ph, gap, bot_x, bot_cap = 30, 24, 12, 50, 30
    ah = (Hc - top_leg - top_ph - gap - bot_x - bot_cap) / 2
    L, Rm = 118, 24
    def rect(y_top_px, h_px):
        return [L / W, 1 - (y_top_px + h_px) / Hc, (W - L - Rm) / W, h_px / Hc]
    axr = fig.add_axes(rect(top_leg + top_ph, ah))
    axp = fig.add_axes(rect(top_leg + top_ph + ah + gap, ah), sharex=axr)
    h, l = rf.draw_lean(axr, axp, reps, labels, t0, t1, fs=11, raw=True)
    plt.setp(axr.get_xticklabels(), visible=False)
    order = [len(h) - 1] + list(range(len(h) - 1))
    l = [l[i] + ("  (1 s mean; faint = 10 Hz)" if i != len(h) - 1 else "") for i in order]
    fig.legend([h[i] for i in order], l, loc="upper left", bbox_to_anchor=(L / W, 1.0), ncol=len(h), frameon=False, fontsize=11,
               handlelength=2.0, columnspacing=2.2, markerscale=1.6, borderaxespad=0.2)
    fig.text(L / W, 6 / Hc, "The real robot appears only as its measured lean (1 Hz IMU samples, black): its joint recording is not "
             "available yet, so there is no robot panel.  Each trace relative to its own balance stand before the switch (tools/replay_gap.py).",
             fontsize=10.5, color=rf.INK2, ha="left", va="bottom")
    fig.canvas.draw()
    img = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()
    def ymap(ax):
        (_, ya), (_, yb) = ax.transData.transform([(t0, 0.0), (t0, 1.0)])
        return lambda v: Hc - (ya + (yb - ya) * v)
    (xa, _), (xb, _) = axr.transData.transform([(0.0, 0.0), (1.0, 0.0)])
    xmap = lambda t: xa + (xb - xa) * t
    boxes = []
    for ax in (axr, axp):
        bb = ax.get_window_extent()
        boxes.append((int(round(Hc - bb.y1)), int(round(Hc - bb.y0)), int(round(bb.x0)), int(round(bb.x1))))
    plt.close(fig)
    faded = img.copy()
    surf = np.array(hex_rgb(rf.SURFACE), np.float32)
    for y0, y1, x0, x1 in boxes:
        reg = faded[y0:y1, x0:x1].astype(np.float32)
        faded[y0:y1, x0:x1] = (0.30 * reg + 0.70 * surf).astype(np.uint8)
    return img, faded, xmap, ymap(axr), ymap(axp), boxes


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("pairs", nargs="+", help="label=<logs/replay/<tag>> recorded with replay_run.sh --record (1-4; 2-3 read best)")
    ap.add_argument("--out", required=True)
    ap.add_argument("--t0", type=float, default=0.0, help="replay s (0 = the policy switch)")
    ap.add_argument("--t1", type=float, default=None, help="default: the end of the shortest replay")
    ap.add_argument("--auto-window", type=float, default=0.0, help="> 0: pick this many s where the sims differ most in roll while walking")
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--fps", type=int, default=25)
    ap.add_argument("--size", default="1920x1080")
    ap.add_argument("--panel-frac", type=float, default=0.52, help="the panels' share of the frame height")
    ap.add_argument("--az-off", type=float, default=20.0, help="camera azimuth off the robot's rear axis (deg; + = behind-right)")
    ap.add_argument("--el", type=float, default=-12.0, help="camera elevation (deg, negative = looking down)")
    ap.add_argument("--dist", type=float, default=3.2, help="camera distance (m)")
    ap.add_argument("--fovy", type=float, default=42.0)
    ap.add_argument("--crf", type=int, default=20)
    ap.add_argument("--stills", default="", help="comma list of replay times: PNG frames next to --out, no video")
    ap.add_argument("--max-frames", type=int, default=0, help="debug: stop after this many frames")
    a = ap.parse_args()

    import mujoco
    from PIL import Image, ImageDraw, ImageFont

    pairs = rf.parse_pairs(a.pairs)
    labels = [l for l, _ in pairs]
    reps = [ra.load_replay(d) for _, d in pairs]
    runs = {os.path.dirname(r["plan"]["log"]) for r in reps}
    if len(runs) > 1:
        sys.exit(f"the replays are of different robot runs: {sorted(runs)}")
    states = []
    for (lab, d), r in zip(pairs, reps):
        t, Q, info = ra.load_state(r)
        states.append((t, Q))
        print(f"[state] {lab}: {info['n']} rows, clock offset {info['offset']:.3f} s (pelvis rms {info['rms_m']:.1e} m), seq gaps "
              f"{info['seq_gaps']}, replay t {t[0]:.1f} .. {t[-1]:.1f} s, falls {r['falls']}")
    t_end = min(min(float(r["sim_t"][-1]) for r in reps), min(float(s[0][-1]) for s in states))
    if a.auto_window > 0:
        t0, t1, sc, md = pick_window(reps, a.auto_window)
        print(f"[window] {t0:.1f} .. {t1:.1f} s: the sims' 1 s roll means differ by {md:.2f} deg on average while walking "
              f"({sc:.1f} deg s in the window)")
    else:
        t0, t1 = a.t0, (a.t1 if a.t1 is not None else t_end)
    t1 = min(t1, t_end)

    W, H = (int(v) for v in a.size.split("x"))
    N = len(reps)
    PH = int(round(H * a.panel_frac)) // 2 * 2
    HB = 46                                    # the command band
    Hc = H - PH - HB
    PW = W // N
    m, adr, nq = build_model(PW, PH, a.fovy)
    d = mujoco.MjData(m)
    renderer = mujoco.Renderer(m, height=PH, width=PW, max_geom=4000)
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    opt = mujoco.MjvOption()
    li = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_LIGHT, "sun")
    light0 = m.light_pos[li].copy()

    # camera paths: the pelvis xy and the heading, smoothed (centred Gaussian: 0.5 s / 1.0 s) on each state's 50 Hz grid
    paths = []
    for t, Q in states:
        yaw = np.unwrap(np.array([ra.yaw_of(q) for q in Q[:, 3:7]]))
        paths.append((t, gauss_smooth(Q[:, 0], 25), gauss_smooth(Q[:, 1], 25), gauss_smooth(yaw, 50)))

    colors = [rf.SERIES[i % len(rf.SERIES)] for i in range(N)]
    rgb = [hex_rgb(c) for c in colors]
    chart, chart_faded, xmap, ymr, ymp, boxes = make_chart(reps, labels, t0, t1, W, Hc)
    f_lab = ImageFont.truetype(FONT_B, 27); f_small = ImageFont.truetype(FONT, 16); f_g = ImageFont.truetype(FONT, 15)
    f_gb = ImageFont.truetype(FONT_B, 18); f_gm = ImageFont.truetype(FONT_M, 18)
    f_hdr = ImageFont.truetype(FONT, 22); f_hdr_m = ImageFont.truetype(FONT_M, 22); f_hdr_b = ImageFont.truetype(FONT_B, 22)
    ink, ink2, surf = hex_rgb(rf.INK), hex_rgb(rf.INK2), hex_rgb(rf.SURFACE)
    run_name = os.path.basename(next(iter(runs)))
    rob = reps[0]

    def val_at(r, key, t):
        return float(np.interp(t, r["sim_t"], r["sim_" + key + "1"]))

    def rob_at(t):
        i = int(np.searchsorted(rob["rob_t"], t, side="right")) - 1
        return (None, None) if i < 0 else (float(rob["rob_roll"][i]), float(rob["rob_pitch"][i]))

    def gauge(dr, x0, y0, c, v_sim, v_rob):
        """roll gauge, needle x10: 0 = up, + (right side down) = clockwise, as the robot seen from behind; ticks every 1 deg to +-3.
        Left column: the numbers (sim = this panel's 1 s mean, robot = its last 1 Hz sample), right: the dial"""
        gw, gh = 318, 124
        dr.rounded_rectangle([x0, y0, x0 + gw, y0 + gh], radius=10, fill=(252, 252, 251, 228))
        dr.text((x0 + 12, y0 + 8), "roll", font=f_gb, fill=ink + (255,))
        dr.text((x0 + 12 + dr.textlength("roll ", font=f_gb), y0 + 10), "(needle x10)", font=f_g, fill=ink2 + (255,))
        dr.rectangle([x0 + 12, y0 + 52, x0 + 32, y0 + 58], fill=c + (255,))
        dr.text((x0 + 40, y0 + 43), f"sim    {v_sim:+.2f}°", font=f_gm, fill=ink + (255,))
        dr.rectangle([x0 + 12, y0 + 85, x0 + 32, y0 + 88], fill=ink + (255,))
        dr.text((x0 + 40, y0 + 75), "robot  —" if v_rob is None else f"robot  {v_rob:+.2f}°", font=f_gm, fill=ink + (255,))
        cx, cy, R = x0 + 240, y0 + 106, 66
        for k in range(-3, 4):
            an = math.radians(10 * k)
            r0 = R - (12 if k % 2 == 0 else 7)
            dr.line([cx + r0 * math.sin(an), cy - r0 * math.cos(an), cx + R * math.sin(an), cy - R * math.cos(an)], fill=ink2 + (255,), width=2)
            if k in (-2, 0, 2):
                s = "0" if k == 0 else f"{k:+d}°"
                tw = dr.textlength(s, font=f_g)
                dr.text((cx + (R + 10) * math.sin(an) - tw / 2, cy - (R + 10) * math.cos(an) - 17), s, font=f_g, fill=ink2 + (255,))
        def needle(v, col, wd, ln):
            an = math.radians(10 * max(-4.0, min(4.0, v)))
            dr.line([cx, cy, cx + ln * math.sin(an), cy - ln * math.cos(an)], fill=col + (255,), width=wd)
        needle(v_sim, c, 6, R - 3)
        if v_rob is not None:
            needle(v_rob, ink, 3, R - 14)
        dr.ellipse([cx - 5, cy - 5, cx + 5, cy + 5], fill=ink + (255,))

    def panel(i, t):
        ts, Q = states[i]
        q = ra.qpos_at(ts, Q, t)
        d.qpos[:] = 0.0
        d.qpos[adr:adr + 7 + Q.shape[1] - 7] = q
        pt, sx, sy, syaw = paths[i]
        lx, ly, yw = float(np.interp(t, pt, sx)), float(np.interp(t, pt, sy)), float(np.interp(t, pt, syaw))
        m.light_pos[li] = light0 + np.array([lx, ly, 0.0])     # the directional light's shadow box follows the robot
        mujoco.mj_forward(m, d)
        look = np.array([lx, ly, 0.92])
        az = math.degrees(yw) + a.az_off
        cam.lookat[:] = look; cam.distance = a.dist; cam.azimuth = az; cam.elevation = a.el
        renderer.update_scene(d, camera=cam, scene_option=opt)
        img = Image.fromarray(renderer.render()).convert("RGBA")
        ov = Image.new("RGBA", img.size, (0, 0, 0, 0))
        dr = ImageDraw.Draw(ov)
        C = Cam(look, a.dist, az, a.el, a.fovy, PW, PH)
        p0 = q[0:3]; zb = quat_R(q[3:7])[:, 2]
        Lz = 1.05
        a0, a1, a2 = C.px(p0), C.px(p0 + Lz * zb), C.px(p0 + np.array([0.0, 0.0, Lz]))
        dr.line([a0, a1], fill=rgb[i] + (255,), width=4)                 # the pelvis z-axis
        dr.line([a0, a2], fill=(255, 255, 255, 235), width=2)             # the plumb line
        dr.ellipse([a0[0] - 4, a0[1] - 4, a0[0] + 4, a0[1] + 4], fill=(255, 255, 255, 255))
        # the label band
        dr.rectangle([0, 0, PW, 50], fill=(8, 12, 18, 170))
        dr.rectangle([0, 0, PW, 6], fill=rgb[i] + (255,))
        dr.rectangle([14, 17, 34, 37], fill=rgb[i] + (255,))
        dr.text((44, 10), labels[i], font=f_lab, fill=(255, 255, 255, 255))
        tag = f"{reps[i]['tag']}  (enc {reps[i]['enc'][:12]})"
        tw = dr.textlength(tag, font=f_small)
        if 44 + dr.textlength(labels[i], font=f_lab) + 24 + tw < PW - 12:
            dr.text((PW - 12 - tw, 18), tag, font=f_small, fill=(200, 205, 212, 255))
        v_r = val_at(reps[i], "roll", t); v_p = val_at(reps[i], "pitch", t)
        rr, rp = rob_at(t)
        gauge(dr, 14, PH - 138, rgb[i], v_r, rr)
        ps = f"pitch  sim {v_p:+.2f}°" + ("" if rp is None else f"   robot {rp:+.2f}°")
        tw = dr.textlength(ps, font=f_g)
        dr.rounded_rectangle([PW - 26 - tw, PH - 44, PW - 12, PH - 14], radius=8, fill=(252, 252, 251, 225))
        dr.text((PW - 19 - tw, PH - 40), ps, font=f_g, fill=ink + (255,))
        dr.text((PW - 12 - dr.textlength("white = vertical, colour = pelvis axis", font=f_g), 58),
                "white = vertical, colour = pelvis axis", font=f_g, fill=(220, 224, 230, 255))
        return np.asarray(Image.alpha_composite(img, ov).convert("RGB"))

    def band(t):
        im = Image.new("RGB", (W, HB), surf)
        dr = ImageDraw.Draw(im)
        vx, vy, wz, ph = ra.cmd_at(rob["segs"], t)
        x = 22
        for txt, f, col in ((f"t {t:+6.1f} s", f_hdr_m, ink), ("command", f_hdr, ink2),
                            (f"vx {vx:+.2f}  vy {vy:+.2f} m/s  wz {wz:+.2f} rad/s", f_hdr_m, ink),
                            (ra.PHASE_TEXT.get(ph, ph) if ph != "balance" else "balance stand (before the switch)", f_hdr_b, ink)):
            dr.text((x, 9), txt, font=f, fill=col)
            x += dr.textlength(txt, font=f) + (40 if f is not f_hdr else 14)
        rt = f"{rob['walk']} · robot run {run_name[5:20]} · {a.speed:g}x speed"
        dr.text((W - 22 - dr.textlength(rt, font=f_hdr), 9), rt, font=f_hdr, fill=ink2)
        dr.line([0, HB - 1, W, HB - 1], fill=hex_rgb(rf.GRID), width=1)
        return np.asarray(im)

    def chart_at(t):
        xc = int(round(xmap(t)))
        img = chart.copy()
        for y0, y1, x0, x1 in boxes:
            if xc < x1:
                img[y0:y1, max(xc, x0):x1] = chart_faded[y0:y1, max(xc, x0):x1]
        im = Image.fromarray(img); dr = ImageDraw.Draw(im)
        for (y0, y1, x0, x1), ym, key in zip(boxes, (ymr, ymp), ("roll", "pitch")):
            if x0 <= xc <= x1:
                dr.line([xc, y0, xc, y1], fill=ink, width=2)
                for i, r in enumerate(reps):
                    yv = min(max(ym(val_at(r, key, t)), y0), y1)
                    dr.ellipse([xc - 6, yv - 6, xc + 6, yv + 6], fill=rgb[i], outline=surf, width=2)
        return np.asarray(im)

    def frame(t):
        out = np.empty((H, W, 3), np.uint8)
        out[:PH] = 12
        for i in range(N):
            out[:PH, i * PW:(i + 1) * PW] = panel(i, t)
            if i:
                out[:PH, i * PW - 2:i * PW + 2] = 12
        out[PH:PH + HB] = band(t)
        out[PH + HB:] = chart_at(t)
        return out

    if a.stills:
        base = os.path.splitext(a.out)[0]
        os.makedirs(os.path.dirname(os.path.abspath(base)), exist_ok=True)
        for s in a.stills.split(","):
            t = float(s)
            p = f"{base}_t{t:+06.1f}.png"
            Image.fromarray(frame(t)).save(p)
            print(f"[still] t {t:+.1f} s -> {p}")
        renderer.close()
        return 0

    nfr = int(math.floor((t1 - t0) / a.speed * a.fps)) + 1
    if a.max_frames:
        nfr = min(nfr, a.max_frames)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    tmp = a.out + ".part.mp4"
    ff = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(a.fps), "-i", "-",
                           "-c:v", "libx264", "-preset", "medium", "-crf", str(a.crf), "-pix_fmt", "yuv420p", "-movflags", "+faststart", tmp],
                          stdin=subprocess.PIPE)
    print(f"[video] {N} panels {PW}x{PH}, t {t0:.1f} .. {t1:.1f} s at {a.speed:g}x, {nfr} frames ({nfr / a.fps:.1f} s) -> {a.out}")
    wall = time.time()
    for k in range(nfr):
        ff.stdin.write(frame(t0 + k * a.speed / a.fps).tobytes())
        if k % (a.fps * 10) == 0:
            print(f"[render] {k}/{nfr} ({time.time() - wall:.0f} s)", flush=True)
    ff.stdin.close(); rc = ff.wait()
    renderer.close()
    if rc != 0:
        print(f"ffmpeg failed rc={rc}"); return 1
    os.replace(tmp, a.out)
    print(f"[done] {a.out}: {nfr} frames, {nfr / a.fps:.1f} s video, rendered in {time.time() - wall:.0f} s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
