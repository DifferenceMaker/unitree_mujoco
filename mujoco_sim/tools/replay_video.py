#!/usr/bin/env python3
"""replay_video.py label=<replay dir> [label=bag:<bag dir>] ... --out video.mp4 -- side-by-side playback of ONE robot run: the REAL robot
from its rosbag and the MuJoCo replays of the same command timeline, with the lean of both in the charts (real2sim, 2026-11-24).

Input: replay dirs of tools/replay_run.sh ... --record (state.bin / state.json = the sim's ground-truth base pose + 27 joints at 50 Hz
of sim time; rows.csv; rig.log; replay_plan.json), all of the SAME robot run (the first dir's plan is the reference), and optionally
the run's robot bag as "label=bag:<~/robot_bags/bag_...>" (tools/bag_read.py + tools/replay_robot.py: the bag's joints and IMU played
back KINEMATICALLY -- no physics -- with t = 0 at the bag's own POLICY SWITCH).
Frame (default 1920x1080):
  top     one panel per input: the H1-2 rendered KINEMATICALLY (MuJoCo offscreen, contacts / gravity off), the camera tracking the
          pelvis from behind and a little to the right (--az-off) along the smoothed heading; a white plumb line and the pelvis
          z-axis (the panel colour; black on the robot) drawn from the pelvis (their angle = the true lean, unmagnified)
  read-out  (--readout below, the default) one row UNDER the panels, a compact read-out under each panel: roll and pitch of that
          panel vs the robot's (1 s means; the robot's from the bag, else its last 1 Hz LEAN sample) and a small roll dial (needle
          x10). Nothing lies over a panel's picture but its label bar (and a "robot out of view" marker). --readout inside: the
          older roll gauge + pitch box in the picture
          The ROBOT panel: joints as recorded (table-C encoder-corrected by the Bridge), IMU attitude, height from forward kinematics
          (the lowest sole point on the floor), position from leg odometry ("position estimated") or held ("shown in place",
          --robot-pos inplace): /dog_odom is all zero in these bags
  middle  t (s since the policy switch), the command vx / vy / wz and its phase
  bottom  ROLL and PITCH strips over the whole window (tools/replay_figure.py's draw_lean: the robot in black -- from the bag at its
          full rate, thin, + its 1 s mean, bold; without a bag its 1 Hz LEAN samples --, each sim in its panel colour, walking
          commands shaded), a moving cursor; right of the cursor faded
Time base and baselines = tools/replay_gap.py's (tools/replay_align.py): t = 0 at the policy switch, each side relative to its own
balance stand (the robot: the median of its tab log's LEAN lines before the switch, also for the bag trace).

  MUJOCO_GL=egl ~/miniconda3/envs/tv/bin/python tools/replay_video.py \
      "robot (real, playback)=bag:$HOME/robot_bags/bag_2026-11-23_091854_balance_lm7s_enc02" \
      "sim, ankle gap P6=logs/replay/vid_lm7s_enc02_P6" --speed 2 --out logs/replay/video/real_lm7s_enc02_full_2x.mp4
  ... --auto-window 30 --speed 1         the 30 s (walking >= 30 % of it) where the robot and the sims differ most (with a bag: the
                                         (roll, pitch) distance of the 1 s means; without: the sims' roll among themselves)
  ... --t0 85 --t1 115                   a fixed window;  --stills 90,100  PNG frames at these replay times instead of a video
A third panel ("sim, pre-bag fit=logs/replay/<dir>") is one more label=dir argument.

THE SAME VIEWPOINT AS THE FOOTAGE (2026-11-30: "make it so the camera angles of real and sim are the same"):
  --cam-json <camera.json> (tools/footage_camera.py: the webcam fitted to the floor tape, the scale from the robot's height, the robot's
  start pose) puts each rendered panel's camera where the real camera stood RELATIVE TO THE ROBOT at --t0: the panel's own robot pose
  at t0 (pelvis xy, heading) is the origin, the camera's eye / axes / roll / vertical fov are the footage's. The sim is rendered at the
  footage's full aspect and cropped with the SAME window as the footage panel (--crop-x), so both show the same piece of the picture.
  The octagon tape is drawn on the sim floor where the camera fit put it relative to the robot. In this view the sim picture carries
  no lean lines (like the camera panel); the lean is in the read-out row and the strips. With the run's bag (--chart-bag <bag dir>)
  the robot's black trace is the bag's IMU at full rate (the tab log's 1 Hz samples only where the bag does not reach).

A HOMING RUN'S MAP AND RECORD (2026-12-01: "make a video of how the robot homed ... in the same 3 way video ... add a table"):
  --homing-row (needs --chart-bag; tools/homing_map_row.py) adds a row of --homing-row-h px between the read-out row and the command
  band: a top-down map in the localiser's frame (the saved point cloud --map-pcd faint, the table edge, A, W with its acceptance ring,
  the planned line, the robot's localiser path growing with the video and coloured by the commanded forward speed, its pose and
  command arrow, the phase; each sim's pelvis path anchored at the robot's start pose) and the run's record as a table (phases with
  t / duration, distance walked, the error at the balance request and at READY, the acceptance from --homing-cfg, max |roll| / |pitch|
  on the walk, the Bridge loop mean, and J / roll r / pitch r of each sim panel from --homing-scores, eval jsons in panel order, run
  --homing-run). A taller --size keeps the 640x360 panels: e.g. --size 1920x1440 --panel-frac 0.25 --homing-row-h 520.
"""
import argparse
import math
import os
import json
import subprocess
import sys
import time

os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import replay_align as ra  # noqa: E402
import replay_figure as rf  # noqa: E402
import replay_robot as rr  # noqa: E402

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
    {extra}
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


def tape_xml(octagon, stripe=0.10, width=0.05):
    """the octagon floor tape as a mocap body of red / white stripes (vertices in the robot start frame, m), and the fixed camera"""
    g = []
    V = np.asarray(octagon, float)
    for k in range(len(V)):
        a, b = V[k, :2], V[(k + 1) % len(V), :2]
        L = float(np.linalg.norm(b - a)); n = max(1, int(round(L / stripe))); yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        for i in range(n):
            c = a + (b - a) * (i + 0.5) / n
            rgba = "0.85 0.12 0.12 1" if i % 2 == 0 else "0.95 0.95 0.95 1"
            g.append(f'<geom type="box" size="{L / n / 2:.4f} {width / 2:.4f} 0.0015" pos="{c[0]:.4f} {c[1]:.4f} 0.0015" '
                     f'euler="0 0 {math.degrees(yaw):.3f}" rgba="{rgba}" contype="0" conaffinity="0"/>')     # MJCF euler: degrees
    return f'<body name="tape" mocap="true">{"".join(g)}</body><camera name="fixedcam" pos="0 0 2" mode="fixed"/>'


def build_model(w, h, fovy, extra=""):
    import mujoco
    try:
        from homing_video_render import robot_xml_with_hands, ROBOT_XML   # the hand790 plant + the Inspire hand meshes (visual)
        child = mujoco.MjSpec.from_string(robot_xml_with_hands())
    except Exception as e:  # noqa: BLE001
        print(f"[model] no hand meshes ({e}); the plain robot")
        from homing_video_render import ROBOT_XML
        child = mujoco.MjSpec.from_file(ROBOT_XML)
    spec = mujoco.MjSpec.from_string(SCENE.format(w=w, h=h, fovy=fovy, extra=extra))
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


class FootCam:
    """the footage's camera placed relative to one panel's robot (cam_robot_frame of footage_camera.py) -> world eye / axes, the MuJoCo
    camera (pos, quat: the camera looks along its -z, x right, y up) and the pinhole projection on the CROPPED panel:
        u = s (W/2 + f (v.R) / (v.F)) - x0 s,   v = s (H/2 - f (v.U) / (v.F)),   f = (H/2) / tan(fovy / 2),  s = PH / H"""

    def __init__(self, crf, x0, y0, yaw0, crop_x, PH):
        c, s_ = math.cos(yaw0), math.sin(yaw0)
        Rz = np.array([[c, -s_, 0.0], [s_, c, 0.0], [0.0, 0.0, 1.0]])           # robot start frame -> world
        self.eye = np.array([x0, y0, 0.0]) + Rz @ np.asarray(crf["eye"])
        self.F, self.R, self.U = (Rz @ np.asarray(crf[k]) for k in ("forward", "right", "up"))
        self.W, self.H, self.fovy = crf["W"], crf["H"], crf["fovy"]
        self.f = (self.H / 2) / math.tan(math.radians(self.fovy) / 2)
        self.s = PH / self.H
        self.crop_x = crop_x
        self.Wr = int(round(self.W * self.s)) // 2 * 2
        M = np.stack([self.R, self.U, -self.F], axis=1)
        import mujoco
        self.quat = np.zeros(4)
        mujoco.mju_mat2Quat(self.quat, M.flatten())

    def px(self, p):
        v = np.asarray(p) - self.eye
        z = float(v @ self.F)
        return (self.s * (self.W / 2 + self.f * float(v @ self.R) / z) - self.crop_x * self.s, self.s * (self.H / 2 - self.f * float(v @ self.U) / z))


class RealVideo:
    """the camera footage of the run as a panel: "label=video:<file.mp4>@<replay t of its first frame>". Cropped about its centre to the
    panel's aspect (full height kept, so the footage's vertical field of view IS the panel's) and scaled to the panel. frame(t) reads
    sequentially for a video (ffmpeg resamples to the output rate); still(t) seeks one frame."""

    def __init__(self, spec, PW, PH, fps, speed, crop_x=None):
        path, _, off = spec.rpartition("@")
        self.path, self.off = os.path.expanduser(path), float(off)
        w, h, dur = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries", "stream=width,height,duration",
                                    "-of", "csv=p=0", self.path], capture_output=True, text=True).stdout.strip().split(",")[:3]
        if dur in ("N/A", ""):                                          # an .mkv (guvcview) has no stream duration: the container's
            dur = subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", self.path],
                                 capture_output=True, text=True).stdout.strip()
        self.w, self.h, self.dur = int(w), int(h), float(dur)
        cw = int(round(self.h * PW / PH)) // 2 * 2
        self.crop_x = (self.w - cw) // 2 if crop_x is None or crop_x < 0 else int(min(max(crop_x, 0), self.w - cw))
        self.vf = f"crop={cw}:{self.h}:{self.crop_x}:0,scale={PW}:{PH}"
        self.PW, self.PH, self.fps, self.speed = PW, PH, fps, speed
        self.proc, self.last = None, np.full((PH, PW, 3), 12, np.uint8)

    def t_end(self):
        return self.off + self.dur

    def still(self, t):
        if not 0.0 <= t - self.off <= self.dur:
            return self.last
        raw = subprocess.run(["ffmpeg", "-v", "error", "-ss", f"{t - self.off:.4f}", "-i", self.path, "-frames:v", "1", "-vf", self.vf,
                              "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], capture_output=True).stdout
        return np.frombuffer(raw, np.uint8).reshape(self.PH, self.PW, 3) if len(raw) == self.PW * self.PH * 3 else self.last

    def frame(self, t):
        if t < self.off - 1e-6:
            return self.last
        if self.proc is None:
            self.proc = subprocess.Popen(["ffmpeg", "-v", "error", "-ss", f"{t - self.off:.4f}", "-i", self.path, "-vf",
                                          f"setpts=PTS/{self.speed:g},fps={self.fps}," + self.vf, "-f", "rawvideo", "-pix_fmt", "rgb24", "-"],
                                         stdout=subprocess.PIPE)
        raw = self.proc.stdout.read(self.PW * self.PH * 3)
        if len(raw) == self.PW * self.PH * 3:
            self.last = np.frombuffer(raw, np.uint8).reshape(self.PH, self.PW, 3)
        return self.last


def fixed_camera(x0, y0, yaw0, h, pitch, u, v, face, fovy, PW, PH, L=4.0):
    """a camera FIXED in the world, placed like the real one: at height h (m), pitched down by `pitch` (deg), seeing the point on the
    floor under the pelvis at t0 (x0, y0) at the panel pixel (u, v), the robot's heading turned `face` deg off "straight at the camera"
    (+ = its chest toward the picture's right). Pinhole: k = (PH / 2) / tan(fovy / 2); the pixel's ray k F + (u - PW/2) R - (v - PH/2) U
    meets the floor after s = h / -ray_z, so the eye = (x0, y0) - s ray_xy. Returns MuJoCo's free-camera (lookat, distance, az, el)."""
    th = math.radians(pitch)
    al = yaw0 - math.pi - math.radians(face)                 # the optical axis' azimuth: the robot's heading = al + 180 deg + face
    F = np.array([math.cos(th) * math.cos(al), math.cos(th) * math.sin(al), -math.sin(th)])
    U = np.array([math.sin(th) * math.cos(al), math.sin(th) * math.sin(al), math.cos(th)])
    Rt = np.cross(F, U)
    k = (PH / 2) / math.tan(math.radians(fovy) / 2)
    ray = k * F + (u - PW / 2) * Rt - (v - PH / 2) * U
    assert ray[2] < 0, "[fixed-cam] the pixel (u, v) is above the horizon"
    s = h / -ray[2]
    eye = np.array([x0 - s * ray[0], y0 - s * ray[1], h])
    return eye + L * F, L, math.degrees(al), -pitch


def pick_window(reps, span, robot=None, segs=None, min_moving=0.3, step=0.5):
    """the span-s window (at least min_moving of it under a walking command) holding the most DISAGREEMENT while walking.
    With a robot (bag series): d(t) = the mean over the sims of the (roll, pitch) distance of the 1 s means, robot vs sim,
        d = sqrt((roll_s - roll_r)^2 + (pitch_s - pitch_r)^2)   (deg);
    without: the mean pairwise |roll_a - roll_b| between the sims. Score = the integral of d over the window's walking samples (deg s);
    among the windows within 2 % of the best, the one whose disagreement centroid sits nearest its middle (the cut opens before the walk)"""
    segs = segs if segs is not None else reps[0]["segs"]
    T = min([float(r["sim_t"][-1]) for r in reps] + ([float(robot["t"][-1])] if robot is not None else []))
    dt = 0.1
    tg = np.arange(0.0, T, dt)
    mov = np.array([ra.cmd_at(segs, t)[3] not in ("stand", "balance") for t in tg])
    d = np.zeros_like(tg); n = 0; comp = np.zeros(2)
    if robot is not None:
        rr_, rp_ = np.interp(tg, robot["t"], robot["roll1"]), np.interp(tg, robot["t"], robot["pitch1"])
        for r in reps:
            dr_ = np.interp(tg, r["sim_t"], r["sim_roll1"]) - rr_
            dp_ = np.interp(tg, r["sim_t"], r["sim_pitch1"]) - rp_
            d += np.hypot(dr_, dp_); n += 1
            comp += [np.abs(dr_[mov]).mean() if mov.any() else 0.0, np.abs(dp_[mov]).mean() if mov.any() else 0.0]
    else:
        R = [np.interp(tg, r["sim_t"], r["sim_roll1"]) for r in reps]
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


def make_chart(reps, labels, t0, t1, W, Hc, dpi=100, robot=None, blocks=None, robot_base=None, robot_note="", overlays=None, marks=None,
               footage=False):
    """the chart band as two RGB images (full, future-faded) + pixel maps: x(t), y_roll(v), y_pitch(v), the axes' pixel boxes.
    With a bag series (robot) the robot's trace is the bag's IMU at full rate; where the bag stops before t1, the tab log's 1 Hz LEAN
    samples continue it (dots)"""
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
    hz = float(1.0 / np.median(np.diff(robot["t"]))) if robot is not None else 0.0
    rlab = f"robot (measured: bag IMU, thin = {hz:.0f} Hz, bold = 1 s mean)"
    h, l = rf.draw_lean(axr, axp, reps, labels, t0, t1, fs=11, raw=True, robot=robot, blocks=blocks, overlays=overlays, marks=marks,
                        robot_label=rlab)
    bag_end = float(robot["t"][-1]) if robot is not None else None
    tail = robot is not None and reps and bag_end < t1 - 0.5
    if tail:                                     # the bag stopped before the run's end: the tab log's 1 Hz samples after it
        r = reps[0]
        m = (r["rob_t"] > bag_end) & (r["rob_t"] <= t1 + 1)
        for ax, key in ((axr, "roll"), (axp, "pitch")):
            lo, hi = ax.get_ylim()
            ax.plot(r["rob_t"][m], np.clip(r["rob_" + key][m], lo, hi), ls="none", marker="o", ms=3.6, mfc=rf.ROBOT, mec=rf.SURFACE,
                    mew=0.6, zorder=5)
    plt.setp(axr.get_xticklabels(), visible=False)
    order = [len(h) - 1] + list(range(len(h) - 1))
    l = [l[i] + ("  (1 s mean; faint = 10 Hz)" if 0 <= i < len(reps) else "") for i in order]
    fig.legend([h[i] for i in order], l, loc="upper left", bbox_to_anchor=(L / W, 1.0), ncol=len(h), frameon=False, fontsize=11,
               handlelength=2.0, columnspacing=2.2, markerscale=1.6, borderaxespad=0.2)
    if robot is not None and footage:
        cap = (f"Robot (black): the bag's IMU at full rate, minus its balance stand (roll {robot_base[0]:+.2f} / pitch "
               f"{robot_base[1]:+.2f} deg, tab LEAN median); each sim minus its own."
               + (f"  Bag to {bag_end:.1f} s, then tab 1 Hz (dots)." if tail else "")
               + "  Sim panels: the footage's camera, fitted to the floor tape.")
    elif robot is not None:
        cap = (f"Robot: bag IMU (LEAN formula) minus its balance stand roll {robot_base[0]:+.2f} / pitch {robot_base[1]:+.2f} deg (tab LEAN "
               f"median, as replay_gap.py); sims minus their own.  {robot_note}")
    elif footage:
        cap = ("Robot (black): its measured lean, the 1 Hz IMU samples of the tab log (no bag).  Each trace relative to its own balance "
               "stand before the switch (tools/replay_gap.py).  Sim panels: the camera of the footage, fitted to the floor tape.")
    else:
        cap = ("The real robot appears only as its measured lean (1 Hz IMU samples, black): no bag given, so there is no robot panel.  "
               "Each trace relative to its own balance stand before the switch (tools/replay_gap.py).")
    fig.text(L / W, 6 / Hc, cap, fontsize=10.5, color=rf.INK2, ha="left", va="bottom")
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


ROBOT_ACCENT = (236, 236, 230)      # the robot panel's swatch on the dark label band (its traces are black on the light chart)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("pairs", nargs="+", help="label=<logs/replay/<tag>> recorded with replay_run.sh --record, or label=bag:<robot bag dir> "
                                             "(1-4 panels; 2-3 read best)")
    ap.add_argument("--out", required=True)
    ap.add_argument("--t0", type=float, default=0.0, help="replay s (0 = the policy switch)")
    ap.add_argument("--t1", type=float, default=None, help="default: the end of the shortest replay / the bag's joint stream")
    ap.add_argument("--auto-window", type=float, default=0.0, help="> 0: pick this many s where the panels differ most while walking")
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--fps", type=int, default=25)
    ap.add_argument("--size", default="1920x1080")
    ap.add_argument("--panel-frac", type=float, default=0.52, help="the panels' share of the frame height")
    ap.add_argument("--az-off", type=float, default=20.0, help="camera azimuth off the robot's rear axis (deg; + = behind-right)")
    ap.add_argument("--el", type=float, default=-12.0, help="camera elevation (deg, negative = looking down)")
    ap.add_argument("--dist", type=float, default=3.2, help="camera distance (m)")
    ap.add_argument("--fovy", type=float, default=42.0)
    ap.add_argument("--crf", type=int, default=20)
    ap.add_argument("--robot-pos", default="legodo", choices=("legodo", "inplace"),
                    help="the robot panel's base position: leg odometry (stance foot held on the floor) or held at its t = 0 position")
    ap.add_argument("--fixed-cam", default="", help='"h,pitch,u,v,face": a camera fixed in the world like the real one (fixed_camera): '
                    "height m, pitch down deg, the panel pixel of the floor point under the pelvis at t0, the heading off the camera axis deg; "
                    "--fovy = the footage's vertical field of view. Each rendered panel gets it from its OWN robot pose at t0")
    ap.add_argument("--cam-json", default="", help="tools/footage_camera.py's camera.json: every rendered panel seen from the footage's "
                    "camera, placed relative to that panel's robot at --t0 like the real camera to the real robot (+ the floor tape)")
    ap.add_argument("--crop-x", type=float, default=-1.0, help="the footage panel's crop window, left edge in footage px (default: "
                    "centred); with --cam-json the sim panels are cropped the same way")
    ap.add_argument("--series-start", type=int, default=0, help="the first sim's colour index (1 = orange: a P6 panel keeps its colour "
                                                                 "when the P0 panel is left out)")
    ap.add_argument("--stills", default="", help="comma list of replay times: PNG frames next to --out, no video")
    ap.add_argument("--max-frames", type=int, default=0, help="debug: stop after this many frames")
    ap.add_argument("--chart-bag", default="", help="the run's robot bag for the strips and the roll read-outs only (the robot's "
                                                    "full-rate lean, black), WITHOUT a bag panel: e.g. camera footage | sim | sim")
    ap.add_argument("--homing-row", action="store_true", help="add the homing map + record row (tools/homing_map_row.py; needs --chart-bag)")
    ap.add_argument("--homing-row-h", type=int, default=520, help="the homing row's height (px)")
    ap.add_argument("--homing-scores", default="", help="eval jsons of tools/plant_fit_cl.py, one per sim panel in panel order (comma list)")
    ap.add_argument("--homing-run", default="", help="the run's key in those jsons (tools/plant_fit_cl.py RUNS, e.g. 1201home)")
    ap.add_argument("--map-pcd", default="", help="the saved map's point cloud (GlobalMap.pcd; floor.yaml next to it) as the map's background")
    ap.add_argument("--homing-cfg", default="", help="DecisionModule/main/services/homing_plan.py: the acceptance limits (HomingConfig)")
    ap.add_argument("--readout", default="below", choices=("below", "inside"),
                    help="below (default): each panel's roll / pitch read-out in a row UNDER its panel, nothing over the picture but the "
                         "label bar; inside: the older roll gauge + pitch box drawn in the picture")
    a = ap.parse_args()

    import mujoco
    from PIL import Image, ImageDraw, ImageFont

    if a.series_start:
        rf.SERIES = rf.SERIES[a.series_start:] + rf.SERIES[:a.series_start]
    pairs = rf.parse_pairs(a.pairs)
    kinds = ["bag" if d.startswith("bag:") else "ol" if d.startswith("ol:") else "video" if d.startswith("video:") else "sim"
             for _, d in pairs]
    if kinds.count("bag") > 1:
        sys.exit("one robot bag per video")
    sim_pairs = [(l, d) for (l, d), k in zip(pairs, kinds) if k == "sim"]
    reps = [ra.load_replay(d) for _, d in sim_pairs]
    runs = {os.path.dirname(r["plan"]["log"]) for r in reps}
    if len(runs) > 1:
        sys.exit(f"the replays are of different robot runs: {sorted(runs)}")
    R = None
    bag = os.path.expanduser(pairs[kinds.index("bag")][1][4:]) if "bag" in kinds else (os.path.expanduser(a.chart_bag) if a.chart_bag else None)
    if bag:
        R = rr.load_robot(bag, plan=reps[0]["plan"] if reps else None)       # exits if the bag is another run than the plan's
        al = R["align"]
        print(f"[bag] {R['bag']}: switch {al['balance']} -> {al['walk']} from /MovementModule/policy_active; residuals tab line "
              f"{al['res_tab'] * 1e3:+.1f} ms, first command {al['res_cmd'] * 1e3:+.1f} ms, LEAN-line fit {al['res_lean'] * 1e3:+.1f} ms; "
              f"robot baseline (tab LEAN median) roll {R['base'][0]:+.3f} pitch {R['base'][1]:+.3f} (the bag's own balance median "
              f"{R['own_base'][0]:+.3f} / {R['own_base'][1]:+.3f})")
        lc = al["lean_check"]
        if lc:
            print(f"[bag] vs the tab's {lc['n']} LEAN lines at lag 0: roll |err| max {lc['roll_absmax_at0']:.3f} rms {lc['roll_rms_at0']:.3f} "
                  f"deg, pitch |err| max {lc['pitch_absmax_at0']:.3f} deg; bag t {R['rob_t'][0]:+.1f} .. {R['rob_t'][-1]:+.1f} s")
    plan = reps[0]["plan"] if reps else R["plan"]
    segs = plan["segments"]
    blocks = ra.blocks_of(segs)
    run_name = os.path.basename(os.path.dirname(plan["log"]))
    walk = plan["walk"]
    robot = {k[4:]: v for k, v in R.items() if k.startswith("rob_")} if R else None

    # the panels in the order given: (kind, label, colour, (t, Q), replay or None)
    states, panels = [], []
    si = 0
    for (lab, d), k in zip(pairs, kinds):
        if k == "sim":
            r = reps[si]
            t, Q, info = ra.load_state(r)
            print(f"[state] {lab}: {info['n']} rows, clock offset {info['offset']:.3f} s (pelvis rms {info['rms_m']:.1e} m), seq gaps "
                  f"{info['seq_gaps']}, replay t {t[0]:.1f} .. {t[-1]:.1f} s, falls {r['falls']}")
            panels.append({"kind": "sim", "label": lab, "hex": rf.SERIES[si % len(rf.SERIES)], "state": (t, Q), "rep": r})
            si += 1
        elif k == "ol":
            z = np.load(os.path.join(os.path.expanduser(d[3:]), "state.npz"))
            meta = json.loads(str(z["meta"]))
            if R is not None and meta["bag"] != R["bag"]:
                sys.exit(f"the open-loop run {d} is of {meta['bag']}, not of {R['bag']}")
            panels.append({"kind": "ol", "label": lab, "hex": rf.SERIES[si % len(rf.SERIES)], "state": (z["t"], z["Q"]), "rep": None,
                           "S": z["S"], "syncs": z["syncs"], "meta": meta})
            print(f"[state] {lab}: open loop ({meta['mode']}, window {meta['window']:g} s, d {meta['d']:+.3f}), {len(z['t'])} rows, "
                  f"{len(z['syncs'])} re-syncs, replay t {z['t'][0]:.1f} .. {z['t'][-1]:.1f} s")
            si += 1
        elif k == "video":
            panels.append({"kind": "video", "label": lab, "hex": rf.ROBOT, "state": None, "rep": None, "spec": d[6:]})
        else:
            panels.append({"kind": "bag", "label": lab, "hex": rf.ROBOT, "state": None, "rep": None})
    if R and "bag" in kinds:                       # --chart-bag: the bag feeds the charts, no panel to place
        anchor = None
        sp = next((p for p in panels if p["kind"] == "sim"), None)
        if sp:                                       # the robot starts where the first sim starts: light and floor read alike
            q0 = ra.qpos_at(*sp["state"], 0.0)
            anchor = (float(q0[0]), float(q0[1]), ra.yaw_of(q0[3:7]))
        t, Q, info = rr.robot_state(R, a.robot_pos, anchor=anchor)
        p = next(p for p in panels if p["kind"] == "bag")
        p["state"] = (t, Q)
        print(f"[state] {p['label']}: {info['n']} frames at {info['hz']:g} Hz, replay t {t[0]:.1f} .. {t[-1]:.1f} s, pelvis z median "
              f"{info['z_med']:.3f} m, position: {'leg odometry' if a.robot_pos == 'legodo' else 'held in place'}")
    ends = [float(r["sim_t"][-1]) for r in reps] + [float(p["state"][0][-1]) for p in panels if p["state"] is not None]
    t_end = min(ends)
    if a.auto_window > 0:
        t0, t1, sc, md = pick_window(reps, a.auto_window, robot=robot, segs=segs)
        what = "robot vs sim (roll, pitch) 1 s means" if robot is not None else "the sims' 1 s roll means"
        print(f"[window] {t0:.1f} .. {t1:.1f} s: {what} differ by {md:.2f} deg on average while walking ({sc:.1f} deg s in the window)")
    else:
        t0, t1 = a.t0, (a.t1 if a.t1 is not None else t_end)
    t1 = min(t1, t_end)

    W, H = (int(v) for v in a.size.split("x"))
    N = len(panels)
    PH = int(round(H * a.panel_frac)) // 2 * 2
    HB = 46                                    # the command band
    HR = 58 if a.readout == "below" else 0     # the read-out row under the panels
    HM = a.homing_row_h if a.homing_row else 0  # the homing map + record row (--homing-row)
    Hc = H - PH - HR - HB - HM
    PW = W // N
    for p in panels:
        if p["kind"] == "video":
            p["src"] = RealVideo(p["spec"], PW, PH, a.fps, a.speed, a.crop_x)
            t1 = min(t1, p["src"].t_end())
            print(f"[footage] {p['label']}: {p['src'].path} ({p['src'].w}x{p['src'].h}, {p['src'].dur:.1f} s), its first frame = replay t "
                  f"{p['src'].off:.2f} s, crop {p['src'].vf}")
    CJ = json.load(open(a.cam_json))["cam_robot_frame"] if a.cam_json else None
    Wr = int(round(CJ["W"] * PH / CJ["H"])) // 2 * 2 if CJ else PW
    m, adr, nq = build_model(max(PW, Wr), PH, CJ["fovy"] if CJ else a.fovy, tape_xml(CJ["octagon"]) if CJ else "")
    d = mujoco.MjData(m)
    renderer = mujoco.Renderer(m, height=PH, width=PW, max_geom=4000)
    renderer_fc = mujoco.Renderer(m, height=PH, width=Wr, max_geom=4000) if CJ else None
    cid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "fixedcam") if CJ else -1
    crop_x = next((p["src"].crop_x for p in panels if p["kind"] == "video"), (CJ["W"] - CJ["H"] * PW / PH) / 2 if CJ else 0)
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    opt = mujoco.MjvOption()
    li = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_LIGHT, "sun")
    light0 = m.light_pos[li].copy()

    # camera paths: the pelvis xy and the heading, smoothed (centred Gaussian: 0.5 s / 1.0 s) on each state's own grid
    for p in panels:
        if p["state"] is None:
            p["rgb"] = (236, 236, 232)
            continue
        t, Q = p["state"]
        hz = 1.0 / float(np.median(np.diff(t)))
        yaw = np.unwrap(np.array([ra.yaw_of(q) for q in Q[:, 3:7]]))
        p["path"] = (t, gauss_smooth(Q[:, 0], 0.5 * hz), gauss_smooth(Q[:, 1], 0.5 * hz), gauss_smooth(yaw, 1.0 * hz))
        p["rgb"] = ROBOT_ACCENT if p["kind"] == "bag" else hex_rgb(p["hex"])
    if a.fixed_cam:
        fc = [float(x) for x in a.fixed_cam.split(",")]
        for p in panels:
            if p["state"] is None:
                continue
            pt, sx, sy, syaw = p["path"]
            p["fcam"] = fixed_camera(float(np.interp(t0, pt, sx)), float(np.interp(t0, pt, sy)), float(np.interp(t0, pt, syaw)),
                                     fc[0], fc[1], fc[2], fc[3], fc[4], a.fovy, PW, PH)
            print(f"[fixed-cam] {p['label']}: eye {np.round(p['fcam'][0] - p['fcam'][1] * Cam(p['fcam'][0], *p['fcam'][1:], a.fovy, PW, PH).f, 2)} "
                  f"az {p['fcam'][2]:.1f} el {p['fcam'][3]:.1f}")
    if CJ:
        for p in panels:
            if p["state"] is None:
                continue
            pt, sx, sy, syaw = p["path"]
            p["footcam"] = FootCam(CJ, float(np.interp(t0, pt, sx)), float(np.interp(t0, pt, sy)), float(np.interp(t0, pt, syaw)), crop_x, PH)
            p["tape_pose"] = (float(np.interp(t0, pt, sx)), float(np.interp(t0, pt, sy)), float(np.interp(t0, pt, syaw)))
            fc = p["footcam"]
            print(f"[cam-json] {p['label']}: eye {np.round(fc.eye, 2)} (the robot at t0 {t0:+.1f} s: {np.round(p['tape_pose'][:2], 2)}, "
                  f"heading {math.degrees(p['tape_pose'][2]):+.1f} deg), fovy {fc.fovy:.1f}, sim render {fc.Wr}x{PH} cropped at x {crop_x * fc.s:.0f}")
    pos_note = ("position estimated (leg odometry)" if a.robot_pos == "legodo" else "shown in place") if R else ""
    robot_note = (f"Robot position: {'leg odometry' if a.robot_pos == 'legodo' else 'held in place'} (/dog_odom is all zero)."
                  if R and "bag" in kinds else "")
    if any(p["kind"] == "ol" for p in panels):
        robot_note = "Open loop: minus the robot's baseline; ticks / lines = re-syncs."
    base = R["base"] if R else (0.0, 0.0)
    overlays, marks = [], None
    for p in panels:
        if p["kind"] != "ol":
            continue
        S, T = p["S"], p["state"][0]
        brk = np.nonzero(np.diff(S[:, 4]) != 0)[0] + 1                 # a re-sync: break the line (the snap back is the gap)
        ins = lambda v: np.insert(v.astype(float), brk, np.nan)
        p["ol_roll"], p["ol_pitch"] = S[:, 0] - base[0], S[:, 1] - base[1]
        overlays.append({"t": ins(T), "roll": ins(p["ol_roll"]), "pitch": ins(p["ol_pitch"]), "color": p["hex"], "lw": 1.3,
                         "label": p["label"].split(" (")[0] + f" (raw 100 Hz, re-synced every {p['meta']['window']:g} s: ticks)"})
        marks = {"times": p["syncs"], "color": p["hex"]}
    homing = None
    if a.homing_row:
        if R is None:
            sys.exit("--homing-row needs the run's bag (--chart-bag)")
        import homing_map_row as hmr
        sims_ = [(p["label"], p["rgb"], p["state"]) for p in panels if p["kind"] == "sim"]
        sc_ = []
        for (lab_, rgb_, _), f_ in zip(sims_, [x for x in a.homing_scores.split(",") if x]):
            o_ = json.load(open(f_))["runs"][a.homing_run]
            sc_.append((lab_.split(" (")[0].replace("sim · ", "").replace(" plant", ""), rgb_, o_))
        homing = hmr.HomingRow(R["B"], plan, sims_, sc_, W, HM, pcd=a.map_pcd or None, homing_cfg=a.homing_cfg or None, t_end=t1)
        print(f"[homing] {json.dumps(homing.summary(), default=float)}")
    chart, chart_faded, xmap, ymr, ymp, boxes = make_chart(reps, [l.split(" (")[0] for l, _ in sim_pairs], t0, t1, W, Hc, robot=robot,
                                                           blocks=blocks, robot_base=R["base"] if R else None, robot_note=robot_note,
                                                           overlays=overlays, marks=marks, footage=any(p["kind"] == "video" for p in panels))
    if HM and chart.shape[0] < Hc:              # matplotlib rounds the figure height down (4.56 in -> 455 px): pad at the TOP, where
        pad = np.full((Hc - chart.shape[0], W, 3), hex_rgb(rf.SURFACE), np.uint8)   # the y maps (measured from Hc down) stay exact
        chart, chart_faded = np.concatenate([pad, chart]), np.concatenate([pad, chart_faded])
    f_lab = ImageFont.truetype(FONT_B, 27); f_small = ImageFont.truetype(FONT, 16); f_g = ImageFont.truetype(FONT, 15)
    f_gb = ImageFont.truetype(FONT_B, 18); f_gm = ImageFont.truetype(FONT_M, 18)
    f_hdr = ImageFont.truetype(FONT, 22); f_hdr_m = ImageFont.truetype(FONT_M, 22); f_hdr_b = ImageFont.truetype(FONT_B, 22)
    fonts_lab = [ImageFont.truetype(FONT_B, z) for z in (27, 25, 23, 22)]; f_sub = ImageFont.truetype(FONT, 14)
    f_lab2 = ImageFont.truetype(FONT_B, 21)     # the head of a two-line label
    ink, ink2, surf = hex_rgb(rf.INK), hex_rgb(rf.INK2), hex_rgb(rf.SURFACE)
    rob1 = reps[0] if reps else None

    def val_at(r, key, t):
        return float(np.interp(t, r["sim_t"], r["sim_" + key + "1"]))

    def rob_at(t):
        """the robot's comparable value: with a bag its 1 s trailing mean at t, without (or outside the bag) its last 1 Hz LEAN sample"""
        if robot is not None and robot["t"][0] <= t <= robot["t"][-1]:
            return float(np.interp(t, robot["t"], robot["roll1"])), float(np.interp(t, robot["t"], robot["pitch1"]))
        if rob1 is None:
            return None, None
        i = int(np.searchsorted(rob1["rob_t"], t, side="right")) - 1
        return (None, None) if i < 0 else (float(rob1["rob_roll"][i]), float(rob1["rob_pitch"][i]))

    def gauge(dr, x0, y0, rows, what="1 s", alpha=228):
        """roll gauge, needle x10: 0 = up, + (right side down) = clockwise, as the robot seen from behind; ticks every 1 deg to +-3.
        rows = [(name, value or None, rgb, needle width)]: left column the numbers (what = 1 s means / now), right the dial"""
        gw, gh = 318, 124
        dr.rounded_rectangle([x0, y0, x0 + gw, y0 + gh], radius=10, fill=(252, 252, 251, alpha))
        dr.text((x0 + 12, y0 + 8), "roll", font=f_gb, fill=ink + (255,))
        dr.text((x0 + 12 + dr.textlength("roll ", font=f_gb), y0 + 10), f"({what}, needle x10)", font=f_g, fill=ink2 + (255,))
        for k, (name, v, c, wd) in enumerate(rows):
            yy = y0 + 43 + 32 * k
            dr.rectangle([x0 + 12, yy + 9 - (wd > 4) * 2, x0 + 32, yy + 12 + (wd > 4) * 1], fill=c + (255,))
            dr.text((x0 + 40, yy), f"{name:6s} —" if v is None else f"{name:6s} {v:+.2f}°", font=f_gm, fill=ink + (255,))
        cx, cy, Rd = x0 + 240, y0 + 106, 66
        for k in range(-3, 4):
            an = math.radians(10 * k)
            r0 = Rd - (12 if k % 2 == 0 else 7)
            dr.line([cx + r0 * math.sin(an), cy - r0 * math.cos(an), cx + Rd * math.sin(an), cy - Rd * math.cos(an)], fill=ink2 + (255,), width=2)
            if k in (-2, 0, 2):
                s_ = "0" if k == 0 else f"{k:+d}°"
                tw = dr.textlength(s_, font=f_g)
                dr.text((cx + (Rd + 10) * math.sin(an) - tw / 2, cy - (Rd + 10) * math.cos(an) - 17), s_, font=f_g, fill=ink2 + (255,))
        for k, (name, v, c, wd) in enumerate(rows):
            if v is None:
                continue
            an = math.radians(10 * max(-4.0, min(4.0, v)))
            ln = Rd - 3 - 11 * k
            dr.line([cx, cy, cx + ln * math.sin(an), cy - ln * math.cos(an)], fill=c + (255,), width=wd)
        dr.ellipse([cx - 5, cy - 5, cx + 5, cy + 5], fill=ink + (255,))

    def label_band(dr, P):
        dr.rectangle([0, 0, PW, 50], fill=(8, 12, 18, 170))
        dr.rectangle([0, 0, PW, 6], fill=P["rgb"] + (255,))
        dr.rectangle([14, 17, 34, 37], fill=P["rgb"] + (255,))
        fl = next((f for f in fonts_lab if 44 + dr.textlength(P["label"], font=f) <= PW - 12), fonts_lab[-1])
        dr.text((44, 10), P["label"], font=fl, fill=(255, 255, 255, 255))

    def panel(i, t):
        P = panels[i]
        if P["kind"] == "video":
            img = Image.fromarray(P["src"].still(t) if a.stills else P["src"].frame(t)).convert("RGBA")
            ov = Image.new("RGBA", img.size, (0, 0, 0, 0))
            label_band(ImageDraw.Draw(ov), P)
            return np.asarray(Image.alpha_composite(img, ov).convert("RGB"))
        ts, Q = P["state"]
        q = ra.qpos_at(ts, Q, t)
        d.qpos[:] = 0.0
        d.qpos[adr:adr + Q.shape[1]] = q
        pt, sx, sy, syaw = P["path"]
        lx, ly, yw = float(np.interp(t, pt, sx)), float(np.interp(t, pt, sy)), float(np.interp(t, pt, syaw))
        m.light_pos[li] = light0 + np.array([lx, ly, 0.0])     # the directional light's shadow box follows the robot
        if "footcam" in P:                                           # the footage's own camera (--cam-json), cropped like the footage
            fc = P["footcam"]
            m.cam_pos[cid] = fc.eye; m.cam_quat[cid] = fc.quat; m.cam_fovy[cid] = fc.fovy
            tx, ty, tyaw = P["tape_pose"]
            d.mocap_pos[0] = [tx, ty, 0.0]; d.mocap_quat[0] = [math.cos(tyaw / 2), 0.0, 0.0, math.sin(tyaw / 2)]
            mujoco.mj_forward(m, d)
            renderer_fc.update_scene(d, camera=cid, scene_option=opt)
            x0 = int(round(crop_x * fc.s))
            img = Image.fromarray(renderer_fc.render()[:, x0:x0 + PW].copy()).convert("RGBA")
            C = fc
        else:
            mujoco.mj_forward(m, d)
            look, dist, az, el = (np.array([lx, ly, 0.92]), a.dist, math.degrees(yw) + a.az_off, a.el) if "fcam" not in P else P["fcam"]
            cam.lookat[:] = look; cam.distance = dist; cam.azimuth = az; cam.elevation = el
            renderer.update_scene(d, camera=cam, scene_option=opt)
            img = Image.fromarray(renderer.render()).convert("RGBA")
            C = Cam(look, dist, az, el, a.fovy, PW, PH)
        ov = Image.new("RGBA", img.size, (0, 0, 0, 0))
        dr = ImageDraw.Draw(ov)
        p0 = q[0:3]; zb = quat_R(q[3:7])[:, 2]
        Lz = 1.05
        a0, a1, a2 = C.px(p0), C.px(p0 + Lz * zb), C.px(p0 + np.array([0.0, 0.0, Lz]))
        clean = "footcam" in P            # the footage's view: nothing over the robot (no lean lines), like the camera panel
        if clean:
            pass
        elif P["kind"] == "bag":
            dr.line([a0, a1], fill=(255, 255, 255, 210), width=7)          # the pelvis z-axis: black with a white rim
            dr.line([a0, a1], fill=ink + (255,), width=4)
        else:
            dr.line([a0, a1], fill=P["rgb"] + (255,), width=4)             # the pelvis z-axis
        if not clean:
            dr.line([a0, a2], fill=(255, 255, 255, 235), width=2)         # the plumb line
            dr.ellipse([a0[0] - 4, a0[1] - 4, a0[0] + 4, a0[1] + 4], fill=(255, 255, 255, 255))
        if not (0 <= a0[0] <= PW and 0 <= a0[1] <= PH):                 # the robot walked out of this (fixed) camera's picture
            side = "left" if a0[0] < 0 else "right" if a0[0] > PW else "below"
            msg = {"left": "‹ robot out of view", "right": "robot out of view ›", "below": "robot out of view (in front)"}[side]
            tw_ = dr.textlength(msg, font=f_gb)
            yy = min(max(a0[1], 70), PH - 190)
            xx = 10 if side == "left" else PW - 22 - tw_ if side == "right" else (PW - tw_) / 2
            dr.rounded_rectangle([xx - 6, yy - 6, xx + tw_ + 8, yy + 28], radius=8, fill=(255, 214, 90, 235))
            dr.text((xx, yy - 2), msg, font=f_gb, fill=ink + (255,))
        # the label band: the label on one line when it fits at >= 22 px, else its head on the band's first line and its "(...)"
        # on a second, smaller one
        dr.rectangle([0, 0, PW, 50], fill=(8, 12, 18, 170))
        dr.rectangle([0, 0, PW, 6], fill=P["rgb"] + (255,))
        dr.rectangle([14, 17, 34, 37], fill=P["rgb"] + (255,))
        lab, sub = P["label"], ""
        fl = next((f for f in fonts_lab if 44 + dr.textlength(lab, font=f) <= PW - 12), None)
        if fl is None and " (" in lab:
            lab, sub = lab.split(" (", 1)
            sub = sub.rstrip(")")
            fl = f_lab2
        fl = fl or fonts_lab[-1]
        if sub:
            dr.text((44, 4), lab, font=fl, fill=(255, 255, 255, 255))
            dr.text((44, 31), sub, font=f_sub, fill=(214, 218, 224, 255))
        else:
            dr.text((44, 10), lab, font=fl, fill=(255, 255, 255, 255))
        narrow = PW < 800
        if P["kind"] == "bag":
            tag = f"{R['bag'][4:21]}  ·  {R['walk']}"
            note = ["joints table-C · IMU attitude · FK height", pos_note] if narrow else \
                ["kinematic playback of the bag: joints (table-C corrected),", f"IMU attitude, height from FK, {pos_note}"]
        elif P["kind"] == "ol":
            mt = P["meta"]
            tag = f"open loop · {mt['mode']} · d {mt['d']:+.3f}"
            note = [] if narrow else [f"the robot's {'measured joints' if mt['mode'] == 'joints' else 'joint commands'}, "
                                      "free base, gravity + floor contact"]
        else:
            tag = f"{P['rep']['tag']}  (enc {P['rep']['enc'][:12]})"
            note = [] if narrow else ["closed-loop MuJoCo replay of the same commands"]
        tw = dr.textlength(tag, font=f_small)
        if not sub and 44 + dr.textlength(lab, font=fl) + 24 + tw < PW - 12:
            dr.text((PW - 12 - tw, 18), tag, font=f_small, fill=(200, 205, 212, 255))
        y = 58
        for line in ([] if clean else note + ([] if narrow else ["white = vertical, " + ("black" if P["kind"] == "bag" else "colour") +
                                                                   " = pelvis axis"])):
            dr.text((PW - 12 - dr.textlength(line, font=f_g), y), line, font=f_g, fill=(220, 224, 230, 255))
            y += 20
        rr_, rp_ = rob_at(t)
        if P["kind"] == "ol":
            # re-sync: a bar filling over the window, flashing at each snap back to the robot's state
            S, T = P["S"], P["state"][0]
            sy = P["syncs"]; k = int(np.searchsorted(sy, t, side="right")) - 1
            since = t - sy[k] if k >= 0 else 0.0
            win = P["meta"]["window"]
            flash = 0 <= since < 0.25
            bx, by, bw = 14, 62, 170
            if flash:     # the snap back to the robot's state: the box turns yellow, the panel gets a yellow frame
                dr.rectangle([0, 0, PW - 1, PH - 1], outline=(255, 214, 90, 255), width=6)
                dr.rounded_rectangle([bx - 6, by - 6, bx + bw + 6, by + 40], radius=8, fill=(255, 214, 90, 245))
                dr.text((bx, by - 3), "RE-SYNC", font=f_gb, fill=ink + (255,))
            else:
                dr.rounded_rectangle([bx - 6, by - 6, bx + bw + 6, by + 40], radius=8, fill=(8, 12, 18, 150))
                dr.text((bx, by - 3), f"re-sync every {win:g} s", font=f_g, fill=(230, 232, 236, 255))
            dr.rectangle([bx, by + 22, bx + bw, by + 30], outline=(200, 205, 212, 255), width=1)
            dr.rectangle([bx, by + 22, bx + int(bw * min(since / win, 1.0)), by + 30], fill=P["rgb"] + (255,))
            o_r = float(np.interp(t, T, P["ol_roll"])); o_p = float(np.interp(t, T, P["ol_pitch"]))
            nr = float(np.interp(t, robot["t"], robot["roll"])) if robot is not None else None
            npi = float(np.interp(t, robot["t"], robot["pitch"])) if robot is not None else None
            rows = [("sim OL", o_r, P["rgb"], 6), ("robot", nr, ink, 3)]
            ps = f"pitch now  sim OL {o_p:+.2f}°" + ("" if npi is None else f"  robot {npi:+.2f}°")
            if a.readout == "inside":
                gauge(dr, 14, PH - 138, rows, what="now")
                tw = dr.textlength(ps, font=f_g)
                dr.rounded_rectangle([PW - 26 - tw, PH - 44, PW - 12, PH - 14], radius=8, fill=(252, 252, 251, 225))
                dr.text((PW - 19 - tw, PH - 40), ps, font=f_g, fill=ink + (255,))
            return np.asarray(Image.alpha_composite(img, ov).convert("RGB"))
        if P["kind"] == "bag":
            rows = [("robot", rr_, ink, 6)]
            ps = "pitch  robot " + ("—" if rp_ is None else f"{rp_:+.2f}°") + "  (1 s mean)"
            if robot is not None and t > robot["t"][-1]:
                dr.text((14, 58), "bag joint stream ended", font=f_gb, fill=(255, 220, 120, 255))
        else:
            v_r = val_at(P["rep"], "roll", t); v_p = val_at(P["rep"], "pitch", t)
            rows = [("sim", v_r, P["rgb"], 6), ("robot", rr_, ink, 3)]
            ps = f"pitch  sim {v_p:+.2f}°" + ("" if rp_ is None else f"   robot {rp_:+.2f}°")
        if a.readout == "inside":   # the older layout: the gauge and the pitch box in the picture (below: readout_row)
            tw = dr.textlength(ps, font=f_g)
            if "footcam" in P:
                gauge(dr, PW - 14 - 318, PH - 138, rows, alpha=185)
                dr.rounded_rectangle([12, PH - 44, 26 + tw, PH - 14], radius=8, fill=(252, 252, 251, 200))
                dr.text((19, PH - 40), ps, font=f_g, fill=ink + (255,))
            else:
                gauge(dr, 14, PH - 138, rows)
                dr.rounded_rectangle([PW - 26 - tw, PH - 44, PW - 12, PH - 14], radius=8, fill=(252, 252, 251, 225))
                dr.text((PW - 19 - tw, PH - 40), ps, font=f_g, fill=ink + (255,))
        return np.asarray(Image.alpha_composite(img, ov).convert("RGB"))

    def readout_row(t):
        """--readout below: one compact read-out UNDER each panel, so nothing but the label bar lies over the picture. Two lines,
        roll and pitch (deg, relative to each side's balance stand): this panel's value and the robot's (1 s means; the robot's from
        the bag, outside the bag its last 1 Hz tab sample), and a small dial with the roll needles x10 (0 = up, + = clockwise)"""
        im = Image.new("RGBA", (W, HR), surf + (255,))
        dr = ImageDraw.Draw(im)
        rr_, rp_ = rob_at(t)
        for i, P in enumerate(panels):
            x0 = i * PW
            if i:
                dr.line([x0, 6, x0, HR - 7], fill=hex_rgb(rf.GRID), width=2)
            if P["kind"] == "sim":
                rows = [("sim", val_at(P["rep"], "roll", t), val_at(P["rep"], "pitch", t), P["rgb"], 5), ("robot", rr_, rp_, ink, 3)]
            elif P["kind"] == "ol":
                T = P["state"][0]
                nr = float(np.interp(t, robot["t"], robot["roll"])) if robot is not None else None
                npi = float(np.interp(t, robot["t"], robot["pitch"])) if robot is not None else None
                rows = [("sim OL", float(np.interp(t, T, P["ol_roll"])), float(np.interp(t, T, P["ol_pitch"])), P["rgb"], 5),
                        ("robot", nr, npi, ink, 3)]
            else:
                rows = [("robot", rr_, rp_, ink, 4)]
            for k, (key, j) in enumerate((("roll", 1), ("pitch", 2))):
                y = 5 + 25 * k
                x = x0 + 14
                dr.text((x, y), key, font=f_gb, fill=ink + (255,))
                x += 62
                for row in rows:
                    v = row[j]
                    dr.rectangle([x, y + 9, x + 14, y + 15], fill=row[3] + (255,))
                    txt = f"{row[0]} " + ("—" if v is None else f"{v:+.2f}°")
                    dr.text((x + 20, y), txt, font=f_gm, fill=ink + (255,))
                    x += 20 + dr.textlength(txt, font=f_gm) + 22
            cx, cy, Rd = x0 + PW - 64, HR - 7, 44                         # the dial: roll x10, ticks every 1 deg to +-3
            for k in range(-3, 4):
                an = math.radians(10 * k)
                r0 = Rd - (10 if k % 2 == 0 else 6)
                dr.line([cx + r0 * math.sin(an), cy - r0 * math.cos(an), cx + Rd * math.sin(an), cy - Rd * math.cos(an)],
                        fill=ink2 + (255,), width=2)
            for k, row in enumerate(rows):
                if row[1] is None:
                    continue
                an = math.radians(10 * max(-4.0, min(4.0, row[1])))
                ln = Rd - 3 - 9 * k
                dr.line([cx, cy, cx + ln * math.sin(an), cy - ln * math.cos(an)], fill=row[3] + (255,), width=row[4])
            dr.ellipse([cx - 4, cy - 4, cx + 4, cy + 4], fill=ink + (255,))
            cap = ["1 s means" if robot is not None or P["kind"] == "sim" else "", "roll x10"]
            for k, line in enumerate(cap):
                dr.text((cx - Rd - 14 - dr.textlength(line, font=f_g), 8 + 20 * k), line, font=f_g, fill=ink2 + (255,))
        dr.line([0, HR - 1, W, HR - 1], fill=hex_rgb(rf.GRID), width=1)
        return np.asarray(im.convert("RGB"))

    def band(t):
        im = Image.new("RGB", (W, HB), surf)
        dr = ImageDraw.Draw(im)
        vx, vy, wz, ph = ra.cmd_at(segs, t)
        sb = plan.get("switch_back")                  # a plan with --switch-back (2026-12-01): after the robot's switch back, say so
        if sb and t >= sb["t_switch_robot"]:
            ph = "balance_back"
        x = 22
        for txt, f, col in ((f"t {t:+6.1f} s", f_hdr_m, ink), ("command", f_hdr, ink2),
                            (f"vx {vx:+.2f}  vy {vy:+.2f} m/s  wz {wz:+.2f} rad/s", f_hdr_m, ink),
                            ({"balance": "balance stand (before the switch)", "balance_back": "balance (the robot switched back)"}.get(
                                ph, ra.PHASE_TEXT.get(ph, ph)), f_hdr_b, ink)):
            dr.text((x, 9), txt, font=f, fill=col)
            x += dr.textlength(txt, font=f) + (40 if f is not f_hdr else 14)
        rt = f"{walk} · robot run {run_name[5:20]} · {a.speed:g}x speed"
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
        rv = rob_at(t) if robot is not None else (None, None)
        for (y0, y1, x0, x1), ym, key, rvv in zip(boxes, (ymr, ymp), ("roll", "pitch"), rv):
            if x0 <= xc <= x1:
                dr.line([xc, y0, xc, y1], fill=ink, width=2)
                for p in panels:
                    if p["kind"] == "sim":
                        yv = min(max(ym(val_at(p["rep"], key, t)), y0), y1)
                        dr.ellipse([xc - 6, yv - 6, xc + 6, yv + 6], fill=p["rgb"], outline=surf, width=2)
                    elif p["kind"] == "ol":
                        yv = min(max(ym(float(np.interp(t, p["state"][0], p["ol_" + key]))), y0), y1)
                        dr.rectangle([xc - 5, yv - 5, xc + 5, yv + 5], fill=p["rgb"], outline=surf, width=2)
                if rvv is not None:
                    yv = min(max(ym(rvv), y0), y1)
                    dr.ellipse([xc - 6, yv - 6, xc + 6, yv + 6], fill=ink, outline=surf, width=2)
        return np.asarray(im)

    def frame(t):
        out = np.empty((H, W, 3), np.uint8)
        out[:PH] = 12
        for i in range(N):
            out[:PH, i * PW:(i + 1) * PW] = panel(i, t)
            if i:
                out[:PH, i * PW - 2:i * PW + 2] = 12
        if HR:
            out[PH:PH + HR] = readout_row(t)
        if HM:
            out[PH + HR:PH + HR + HM] = homing.frame(t)
        out[PH + HR + HM:PH + HR + HM + HB] = band(t)
        out[PH + HR + HM + HB:] = chart_at(t)
        return out

    if a.stills:
        base = os.path.splitext(a.out)[0]
        os.makedirs(os.path.dirname(os.path.abspath(base)), exist_ok=True)
        for s_ in a.stills.split(","):
            t = float(s_)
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
    if renderer_fc is not None:
        renderer_fc.close()
    if rc != 0:
        print(f"ffmpeg failed rc={rc}"); return 1
    os.replace(tmp, a.out)
    print(f"[done] {a.out}: {nfr} frames, {nfr / a.fps:.1f} s video, rendered in {time.time() - wall:.0f} s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
