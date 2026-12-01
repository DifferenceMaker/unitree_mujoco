#!/usr/bin/env python3
"""homing_map_row.py -- the HOMING row of tools/replay_video.py (--homing-row, 2026-12-01): a top-down MAP of a homing run in the
localiser's map frame and a TABLE of the run's record, drawn per video frame under the camera | sim | sim panels.

Everything comes from the run's own records, nothing is typed:
  bag        /lio_sam_ros2/mapping/re_location_odometry (the robot's pose in the saved map, ~5.6 Hz), /MovementModule/cmd_vel (what the
             homing sent, 50 Hz: vx, vy, wz), /BridgeModule/joints_imu_b (the IMU lean, tools/bag_read.py)
  tab logs   DecisionModule.log: the HOME line (its time = the homing's t 0), the "ready" line (cruise, approach -> standoff), the
             "record {...}" line (phases with their times since HOME, work pose W, approach point A, start pose, the error at the
             balance request and at READY); BridgeModule.log: the 1 Hz "loop mean=" lines; MovementModule.log: engaged .. Ctrl-C
  code       the acceptance limits (HomingConfig accept_xy / accept_yaw_deg of DecisionModule/main/services/homing_plan.py)
  scores     the eval jsons of tools/plant_fit_cl.py (J, roll r, pitch r of each sim panel on this run)
The table edge: W + standoff along the work heading (2026-12-01: (0.955, -0.025) + 0.425 m at -1.33 deg = (1.380, -0.035), the mean
of the two T1 samples in workstations.yaml).

MAP: the saved point cloud (GlobalMap.pcd, 0.05-2.0 m above its floor plane, floor.yaml) as faint dots; the table edge (drawn 1 m wide
about its centre, a symbol: the records give its centre and heading only) with the work heading; A; W with its acceptance ring; the
planned line start -> A -> W; the robot's localiser path up to the current time, each piece coloured by the commanded forward speed
(the mean cmd_vel vx over the piece; one neutral ramp light grey = 0 .. black = the cruise speed, colour bar in m/s), its pose
(triangle along the localiser yaw) and the command as an arrow (vx, vy turned into the map by that yaw: 1 m/s = 1.2 m). Each sim's
pelvis path in the same frame: its pose at t = 0 (the walk switch) put on the robot's localiser pose over the stand before HOME
(mean of t -10 .. -4 s: position and yaw), then the sim's own displacement turned by the same angle:
    p_map(t) = p_robot0 + Rz(psi_robot0 - psi_sim0) (p_sim(t) - p_sim0)
The sims replay the robot's commands; they do not localise or re-plan.
"""
import json
import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import bag_read as br  # noqa: E402
import replay_align as ra  # noqa: E402
import replay_figure as rf  # noqa: E402

FONT = "/usr/share/fonts/truetype/noto/NotoSans-Regular.ttf"
FONT_B = "/usr/share/fonts/truetype/noto/NotoSans-Bold.ttf"
FONT_M = "/usr/share/fonts/truetype/noto/NotoSansMono-Regular.ttf"
TLOG = re.compile(r"^(\d\d):(\d\d):(\d\d)\.(\d+) ")
ANSI = re.compile(r"\x1b\[[0-9;]*m")
CMD_RGB = (106, 76, 226)          # the command arrow (violet: no other series uses it)
RAMP = ((184, 184, 184), (11, 11, 11))   # the speed ramp: light grey (0 m/s) .. ink (the cruise speed)
CLOUD = (222, 218, 208)


def tsec(m):
    return int(m.group(1)) * 3600 + int(m.group(2)) * 60 + int(m.group(3)) + float("0." + m.group(4))


def hex_rgb(h):
    h = h.lstrip("#")
    return tuple(int(h[i:i + 2], 16) for i in (0, 2, 4))


def decision_record(tab_dir):
    """the DecisionModule tab log: HOME time (tab clock s), the ready line's numbers, the FINAL record (dict)"""
    out = {"t_home": None, "record": None, "standoff": None, "cruise": None, "map": None, "ws": None}
    for line in open(os.path.join(tab_dir, "DecisionModule.log"), errors="replace"):
        line = ANSI.sub("", line)
        m = TLOG.match(line)
        if not m or "[DecisionModule homing]" not in line:
            continue
        k = re.search(r"cruise ([\d.]+) m/s, approach [\d.]+ m -> standoff ([\d.]+) m", line)
        if k:
            out["cruise"], out["standoff"] = float(k.group(1)), float(k.group(2))
        k = re.search(r"\] HOME (\S+) \(map (\S+)\)", line)
        if k:
            out["t_home"], out["ws"], out["map"] = tsec(m), k.group(1), k.group(2)
        k = re.search(r"\] record (\{.*\})\s*$", line)
        if k:
            out["record"] = json.loads(k.group(1))
            out["t_record"] = tsec(m)
    return out


def loop_means(tab_dir, windows):
    """the Bridge's 1 Hz "loop mean=X" lines (ms): {name: (mean, n, max)} for each (name, t_a, t_b) window (tab clock s)"""
    L = []
    for line in open(os.path.join(tab_dir, "BridgeModule.log"), errors="replace"):
        m, k = TLOG.match(line), re.search(r"loop mean=([\d.]+)", line)
        if m and k:
            L.append((tsec(m), float(k.group(1))))
    L = np.array(L)
    out = {}
    for name, a, b in windows:
        v = L[(L[:, 0] >= a) & (L[:, 0] <= b), 1] if len(L) else np.zeros(0)
        out[name] = (float(v.mean()), int(len(v)), float(v.max())) if len(v) else (None, 0, None)
    return out


def engaged_window(tab_dir):
    """MovementModule engaged (its "engaging on ActionModule conduct" line) .. its Ctrl-C (tab clock s)"""
    a = b = None
    for line in open(os.path.join(tab_dir, "MovementModule.log"), errors="replace"):
        m = TLOG.match(line)
        if not m:
            continue
        if a is None and "engaging on ActionModule conduct" in line:
            a = tsec(m)
        if "Ctrl-C" in line:
            b = tsec(m)
    return a, b


def accept_limits(path):
    """HomingConfig's accept_xy (m) / accept_yaw_deg (deg) from DecisionModule/main/services/homing_plan.py"""
    txt = open(path).read()
    xy = re.search(r"^\s*accept_xy:\s*float\s*=\s*([\d.]+)", txt, re.M)
    yw = re.search(r"^\s*accept_yaw_deg:\s*float\s*=\s*([\d.]+)", txt, re.M)
    return (float(xy.group(1)) if xy else None, float(yw.group(1)) if yw else None)


def read_pcd(path, band=(0.05, 2.0)):
    """GlobalMap.pcd (binary x y z intensity) -> xy [n, 2] of the points band (m) above the floor plane of floor.yaml next to it"""
    b = open(path, "rb").read()
    hdr = b[:b.index(b"DATA binary\n")].decode(errors="replace")
    fields = re.search(r"^FIELDS (.*)$", hdr, re.M).group(1).split()
    i = b.index(b"DATA binary\n") + len(b"DATA binary\n")
    n = int(re.search(r"^POINTS (\d+)", hdr, re.M).group(1))
    P = np.frombuffer(b[i:i + 4 * len(fields) * n], np.float32).reshape(n, len(fields))
    z0 = 0.0
    fy = os.path.join(os.path.dirname(path), "floor.yaml")
    if os.path.exists(fy):
        k = re.search(r"z_floor_under_map_origin:\s*([-\d.]+)", open(fy).read())
        z0 = float(k.group(1)) if k else 0.0
    z = P[:, 2] - z0
    k = (z > band[0]) & (z < band[1])
    return P[k, :2].astype(np.float64)


class HomingRow:
    """the map + table row; frame(t) -> RGB [H, W, 3] for replay time t (s since the walk policy switch)"""

    def __init__(self, bag, plan, sims, scores, W, H, pcd=None, homing_cfg=None, map_w=None, t_end=None):
        from PIL import ImageFont
        self.W, self.H = W, H
        self.Wm = map_w or int(round(W * 0.54))
        self.Wt = W - self.Wm
        B = bag if isinstance(bag, dict) else br.load(bag)
        al = br.align(B)
        ts = al["t_switch"]
        tab = os.path.dirname(plan["log"])
        self.plan = plan
        D = decision_record(tab)
        if D["record"] is None or D["t_home"] is None:
            raise SystemExit(f"{tab}/DecisionModule.log: no HOME line / no record line -- not a homing run")
        self.D, rec = D, D["record"]
        self.t_home = D["t_home"] - plan["t_switch"]                  # HOME on the replay clock (tab clock - the walk switch line)
        L = br.localiser(B)
        if L is None:
            raise SystemExit(f"{B['bag']}: no {br.LOC} in the bag")
        self.Lt, self.Lx, self.Ly, self.Lyaw = L["t"] - ts, L["x"], L["y"], np.unwrap(L["yaw"])
        self.ct, self.cv = B["cmdvel_t"] - ts, B["cmdvel"][:, :3].astype(np.float64)
        # each localiser piece i-1 -> i: the mean commanded vx over its interval (the last command before it when none falls inside)
        self.seg_v = np.zeros(len(self.Lt))
        for i in range(1, len(self.Lt)):
            m = (self.ct >= self.Lt[i - 1]) & (self.ct <= self.Lt[i])
            j = int(np.searchsorted(self.ct, self.Lt[i], side="right")) - 1
            self.seg_v[i] = float(self.cv[m, 0].mean()) if m.any() else (float(self.cv[j, 0]) if j >= 0 else 0.0)
        # the robot's anchor: the localiser over the stand before HOME (before the arm park disturbs the lidar)
        k = (self.Lt >= self.t_home - 6.0) & (self.Lt <= self.t_home + 0.1)
        self.anchor = (float(self.Lx[k].mean()), float(self.Ly[k].mean()), float(self.Lyaw[k].mean()), int(k.sum()))
        # the sims in the map frame
        self.sims = []
        for lab, rgb, (t, Q) in sims:
            q0 = ra.qpos_at(t, Q, 0.0)
            y0 = ra.yaw_of(q0[3:7])
            c, s = math.cos(self.anchor[2] - y0), math.sin(self.anchor[2] - y0)
            d = Q[:, 0:2] - q0[0:2]
            xy = np.stack([self.anchor[0] + c * d[:, 0] - s * d[:, 1], self.anchor[1] + s * d[:, 0] + c * d[:, 1]], 1)
            yaw = self.anchor[2] + np.unwrap(np.array([ra.yaw_of(q) for q in Q[:, 3:7]])) - y0
            self.sims.append({"label": lab, "rgb": rgb, "t": t, "xy": xy, "yaw": yaw})
        # geometry from the record
        self.W_ = rec["work_pose"]
        self.A_ = rec["approach_point"]
        self.S_ = rec["start_pose"]
        hw = math.radians(self.W_[2])
        so = D["standoff"]
        self.edge = (self.W_[0] + so * math.cos(hw), self.W_[1] + so * math.sin(hw), hw)
        self.accept = accept_limits(homing_cfg) if homing_cfg and os.path.exists(homing_cfg) else (None, None)
        # the phases on the replay clock (record times are s since HOME)
        ph = [("RELOC", 0.0)] + [(p[0], float(p[1])) for p in rec["phases"]]
        self.phases = [(n, self.t_home + a) for n, a in ph]
        self.t_ready = next((a for n, a in self.phases if n == "READY"), None)
        self.t_req = self.t_home + float(rec["t_switch_req"]) if rec.get("t_switch_req") is not None else None
        # the table's rows: the alternation after the first PULSE / HOLD up to SWITCH in one row
        rows, i = [], 0
        while i < len(ph):
            n, a = ph[i]
            if n in ("PULSE", "HOLD") and any(p[0] == "SWITCH" for p in ph[i:]):
                j = next(k for k in range(i, len(ph)) if ph[k][0] == "SWITCH")
                cnt = {q: sum(1 for p in ph[i:j] if p[0] == q) for q in ("PULSE", "APPROACH", "HOLD")}
                rows.append(("PULSE ... HOLD", a, ph[j][1] - a, f"{cnt['PULSE']} PULSE, {cnt['APPROACH']} APPROACH, {cnt['HOLD']} HOLD; "
                                                                 f"{rec.get('n_realign', '?')} re-align"))
                i = j
                continue
            b = ph[i + 1][1] if i + 1 < len(ph) else None
            rows.append((n, a, None if b is None else b - a, ""))
            i += 1
        self.rows = [(n, self.t_home + a, d, note) for n, a, d, note in rows]
        # numbers for the table
        t_r = self.t_ready if self.t_ready is not None else self.Lt[-1]
        k = (self.Lt >= self.t_home) & (self.Lt <= t_r)
        self.path_len = float(np.hypot(np.diff(self.Lx[k]), np.diff(self.Ly[k])).sum())
        self.straight = float(math.hypot(self.W_[0] - self.S_[0], self.W_[1] - self.S_[1]))
        roll, pitch = br.lean_of(B["ji_quat"])
        tj = B["ji_t"] - ts
        t_back = (plan.get("switch_back") or {}).get("t_switch_robot", plan["duration"])
        kw = (tj >= 0.0) & (tj <= t_back)
        r1, p1 = br.trailing_mean(tj[kw], roll[kw]), br.trailing_mean(tj[kw], pitch[kw])     # the 1 s means (the step ripple out)
        self.maxlean = (float(np.abs(roll[kw]).max()), float(np.abs(pitch[kw]).max()), float(1.0 / np.median(np.diff(tj[kw]))),
                        float(np.abs(r1).max()), float(np.abs(p1).max()))
        e0, e1 = engaged_window(tab)
        self.loops = loop_means(tab, [("homing", D["t_home"], D["t_home"] + (t_r - self.t_home)), ("engaged", e0 or 0, e1 or 1e9)])
        self.scores = scores
        self.cruise = D["cruise"] or float(np.nanmax(self.cv[:, 0]))
        self.t_end = t_end
        f = lambda p, z: ImageFont.truetype(p, z)
        self.f_t, self.f_tb, self.f_s, self.f_m, self.f_big = f(FONT, 19), f(FONT_B, 21), f(FONT, 16), f(FONT_M, 19), f(FONT_B, 24)
        self.f_h = f(FONT_B, 20)
        self._map_static(pcd)
        self._table_static()

    # ── the map ───────────────────────────────────────────────────────────────────────────────────────────────────────────────
    def _extent(self, ax_w, ax_h):
        """the data box: every path to t_end, A, W, the table edge; + 0.25 m; widened to the axes' aspect (equal scale)"""
        te = self.t_end if self.t_end is not None else 1e9
        k = (self.Lt >= self.t_home - 0.5) & (self.Lt <= te)
        X = [self.Lx[k], [self.A_[0], self.W_[0], self.S_[0], self.edge[0] + 0.15]]
        Y = [self.Ly[k], [self.A_[1], self.W_[1], self.S_[1], self.edge[1] - 0.5, self.edge[1] + 0.5]]
        for s in self.sims:
            kk = (s["t"] >= 0) & (s["t"] <= te)
            X.append(s["xy"][kk, 0]); Y.append(s["xy"][kk, 1])
        x0, x1 = min(np.min(v) for v in X) - 0.25, max(np.max(v) for v in X) + 0.25
        y0, y1 = min(np.min(v) for v in Y) - 0.25, max(np.max(v) for v in Y) + 0.25
        sc = min(ax_w / (x1 - x0), ax_h / (y1 - y0))
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        return cx - ax_w / sc / 2, cx + ax_w / sc / 2, cy - ax_h / sc / 2, cy + ax_h / sc / 2, sc

    def _map_static(self, pcd):
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        Wm, H = self.Wm, self.H
        dpi = 100
        self.ax_box = (86, 96, Wm - 236, H - 88)             # axes in px: left, top, right, bottom
        L_, T_, R_, B_ = self.ax_box
        x0, x1, y0, y1, sc = self._extent(R_ - L_, B_ - T_)
        self.ext, self.sc = (x0, x1, y0, y1), sc
        fig = plt.figure(figsize=(Wm / dpi, H / dpi), dpi=dpi, facecolor=rf.SURFACE)
        ax = fig.add_axes([L_ / Wm, 1 - B_ / H, (R_ - L_) / Wm, (B_ - T_) / H])
        ax.set_facecolor(rf.SURFACE)
        if pcd and os.path.exists(pcd):
            P = read_pcd(pcd)
            k = (P[:, 0] > x0) & (P[:, 0] < x1) & (P[:, 1] > y0) & (P[:, 1] < y1)
            ax.scatter(P[k, 0], P[k, 1], s=0.35, c=[tuple(v / 255 for v in CLOUD)], lw=0, zorder=1, rasterized=True)
            self.pcd_n = int(k.sum())
        else:
            self.pcd_n = 0
        ink, ink2 = rf.INK, rf.INK2
        ex, ey, eh = self.edge
        dx, dy = -math.sin(eh) * 0.5, math.cos(eh) * 0.5
        ax.plot([ex - dx, ex + dx], [ey - dy, ey + dy], color="#6b6a66", lw=7, solid_capstyle="butt", zorder=3)
        ax.annotate("", xy=(ex + 0.22 * math.cos(eh), ey + 0.22 * math.sin(eh)), xytext=(ex, ey),
                    arrowprops=dict(arrowstyle="-|>", color="#6b6a66", lw=1.6), zorder=3)
        ax.text(ex - 0.08, ey + dy - 0.02, f"table edge\n{self.D['ws']}", fontsize=12.5, color=ink2, ha="right", va="top", zorder=4)
        ax.plot([self.S_[0], self.A_[0], self.W_[0]], [self.S_[1], self.A_[1], self.W_[1]], ls=(0, (5, 4)), color=ink2, lw=1.4, zorder=2)
        acc = self.accept[0]
        if acc:
            ax.add_patch(matplotlib.patches.Circle((self.W_[0], self.W_[1]), acc, fill=False, ec=ink, lw=1.4, zorder=4))
        ax.plot([self.A_[0]], [self.A_[1]], marker="D", ms=8, mfc=rf.SURFACE, mec=ink, mew=1.6, zorder=5)
        ax.plot([self.W_[0]], [self.W_[1]], marker="+", ms=13, color=ink, mew=2.0, zorder=5)
        ax.text(self.A_[0], self.A_[1] + 0.09, "A", fontsize=14, color=ink, ha="center", va="bottom", fontweight="bold", zorder=5)
        ax.text(self.W_[0] - 0.02, self.W_[1] + (acc or 0.05) + 0.05, "W", fontsize=14, color=ink, ha="right", va="bottom", fontweight="bold", zorder=5)
        ax.text(self.S_[0], self.S_[1] + 0.12, "start", fontsize=12.5, color=ink2, ha="center", va="bottom", zorder=5)
        ax.set_xlim(x0, x1); ax.set_ylim(y0, y1); ax.set_aspect("equal")
        ax.set_xticks(np.arange(math.ceil(x0 * 2) / 2, x1, 0.5)); ax.set_yticks(np.arange(math.ceil(y0 * 2) / 2, y1, 0.5))
        ax.grid(color=rf.GRID, lw=0.8, zorder=0)
        ax.tick_params(labelsize=12.5, colors=ink2, length=3)
        for sp in ax.spines.values():
            sp.set_color(rf.GRID)
        ax.set_xlabel("map x (m)", fontsize=13, color=ink2, labelpad=2)
        ax.set_ylabel("map y (m)", fontsize=13, color=ink2, labelpad=2)
        fig.canvas.draw()
        img = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()
        (xa, ya), (xb, yb) = ax.transData.transform([(x0, y0), (x1, y1)])
        self.mx = lambda x: xa + (xb - xa) * (x - x0) / (x1 - x0)
        self.my = lambda y: H - (ya + (yb - ya) * (y - y0) / (y1 - y0))
        plt.close(fig)
        from PIL import Image, ImageDraw
        im = Image.fromarray(img)
        dr = ImageDraw.Draw(im)
        dr.text((16, 8), f"Homing {self.D['ws']}: top view, map {self.D['map']} (the localiser's frame)", font=self.f_h, fill=hex_rgb(ink))
        # the right column: colour bar, legend
        cx0, cy0, ch = R_ + 30, T_ + 34, 140
        dr.text((cx0 - 10, T_ - 6), "commanded forward", font=self.f_s, fill=hex_rgb(ink))
        dr.text((cx0 - 10, T_ + 13), "speed vx (m/s)", font=self.f_s, fill=hex_rgb(ink))
        for j in range(ch):
            u = 1.0 - j / (ch - 1)
            dr.line([cx0, cy0 + 10 + j, cx0 + 18, cy0 + 10 + j], fill=self.ramp(u * self.cruise))
        for v in np.arange(0.0, self.cruise + 1e-6, 0.05):
            y = cy0 + 10 + (1.0 - v / self.cruise) * (ch - 1)
            dr.line([cx0 + 18, y, cx0 + 24, y], fill=hex_rgb(ink2))
            lab = f"{v:.2f}"
            dr.text((cx0 + 28, y - 9), lab, font=self.f_s, fill=hex_rgb(ink2))
        dr.text((cx0 - 10, cy0 + ch + 18), "backward = 0", font=self.f_s, fill=hex_rgb(ink2))
        ly = cy0 + ch + 44
        items = [("robot (localiser)", None), ("command (vx, vy)", CMD_RGB)] + [(s["label"], s["rgb"]) for s in self.sims] + [("planned: start, A, W", "dash")]
        if acc:
            items.append((f"W ± {acc:.2f} m (accept)", "ring"))
        if self.pcd_n:
            items.append(("saved map points", "dots"))
        for lab, c in items:
            if c is None:
                dr.polygon([(cx0, ly + 16), (cx0 + 18, ly + 9), (cx0, ly + 2)], fill=hex_rgb(ink))
            elif c == "dash":
                for xx in range(cx0 - 4, cx0 + 22, 8):
                    dr.line([xx, ly + 9, xx + 4, ly + 9], fill=hex_rgb(ink2), width=2)
            elif c == "dots":
                for xx, yy in ((2, 4), (9, 12), (15, 5), (5, 15), (18, 14), (12, 2)):
                    dr.ellipse([cx0 + xx - 1.5, ly + yy - 1.5, cx0 + xx + 1.5, ly + yy + 1.5], fill=(190, 184, 170))
            elif c == "ring":
                dr.ellipse([cx0 + 1, ly + 1, cx0 + 17, ly + 17], outline=hex_rgb(ink), width=2)
            else:
                dr.line([cx0 - 4, ly + 9, cx0 + 22, ly + 9], fill=c, width=4)
            dr.text((cx0 + 30, ly), lab.split(" (J")[0].replace("sim · ", "sim "), font=self.f_s, fill=hex_rgb(ink))
            ly += 24
        dr.text((16, H - 25), "Sims: their pelvis under the robot's commands, from the robot's start pose. They replay; they do not "
                              "localise or re-plan.", font=self.f_s, fill=hex_rgb(ink2))
        self.map_bg = np.asarray(im)

    def ramp(self, v):
        u = min(max(v / self.cruise, 0.0), 1.0)
        a, b = RAMP
        return tuple(int(round(a[i] + (b[i] - a[i]) * u)) for i in range(3))

    def _map_frame(self, t):
        from PIL import Image, ImageDraw
        im = Image.fromarray(self.map_bg.copy())
        dr = ImageDraw.Draw(im)
        L_, T_, R_, B_ = self.ax_box
        dr.rectangle([L_ + 1, T_ + 1, R_ - 1, B_ - 1], outline=None)
        P = lambda x, y: (self.mx(x), self.my(y))
        for s in self.sims:                                           # the sims first: the robot's path on top
            k = (s["t"] >= 0.0) & (s["t"] <= t)
            if k.sum() >= 2:
                xy = s["xy"][k][::2]
                dr.line([P(*p) for p in xy], fill=s["rgb"], width=3, joint="curve")
            if t >= s["t"][0]:
                i = min(int(np.searchsorted(s["t"], t)), len(s["t"]) - 1)
                self._tri(dr, P(*s["xy"][i]), -s["yaw"][i], 11, s["rgb"], (255, 255, 255))
        k = np.nonzero((self.Lt >= self.t_home - 0.5) & (self.Lt <= t))[0]
        if not len(k):                                                # before HOME: the pose only
            k = np.nonzero(self.Lt <= t)[0][-1:]
        for a, b in zip(k[:-1], k[1:]):
            dr.line([P(self.Lx[a], self.Ly[a]), P(self.Lx[b], self.Ly[b])], fill=self.ramp(self.seg_v[b]), width=6)
        if len(k):
            i = k[-1]
            p, yaw = P(self.Lx[i], self.Ly[i]), self.Lyaw[i]
            j = int(np.searchsorted(self.ct, t, side="right")) - 1
            vx, vy, wz = (self.cv[j] if j >= 0 else (0.0, 0.0, 0.0))
            if t > self.ct[-1] or (self.t_ready is not None and t >= self.t_ready + 0.5):
                vx = vy = wz = 0.0
            gx, gy = vx * math.cos(yaw) - vy * math.sin(yaw), vx * math.sin(yaw) + vy * math.cos(yaw)
            if math.hypot(gx, gy) > 0.005:
                q = P(self.Lx[i] + 1.2 * gx, self.Ly[i] + 1.2 * gy)
                self._arrow(dr, p, q, CMD_RGB, 4)
            self._tri(dr, p, -yaw, 13, hex_rgb(rf.INK), (255, 255, 255))
        else:
            vx = vy = wz = 0.0
        # header line 2: the phase and the command now
        ph = self.phase_at(t)
        dr.text((16, 40), "phase", font=self.f_t, fill=hex_rgb(rf.INK2))
        dr.text((16 + 58, 37), ph, font=self.f_big, fill=hex_rgb(rf.INK))
        x = 16 + 58 + dr.textlength(ph, font=self.f_big) + 30
        dr.text((x, 40), "cmd_vel", font=self.f_t, fill=hex_rgb(rf.INK2))
        x += dr.textlength("cmd_vel ", font=self.f_t) + 6
        dr.rectangle([x, 49, x + 14, 55], fill=CMD_RGB)
        dr.text((x + 22, 40), f"vx {vx:+.2f}  vy {vy:+.2f} m/s  wz {wz:+.2f} rad/s", font=self.f_m, fill=hex_rgb(rf.INK))
        return np.asarray(im)

    @staticmethod
    def _tri(dr, p, ang, r, fill, rim):
        """a triangle at pixel p pointing along ang (rad, pixel frame: y down, so pass -yaw)"""
        c, s = math.cos(ang), math.sin(ang)
        pts = [(p[0] + r * 1.3 * c, p[1] + r * 1.3 * s), (p[0] + r * (-0.8 * c - 0.75 * -s), p[1] + r * (-0.8 * s - 0.75 * c)),
               (p[0] + r * (-0.8 * c + 0.75 * -s), p[1] + r * (-0.8 * s + 0.75 * c))]
        dr.polygon(pts, fill=fill, outline=rim, width=2)

    @staticmethod
    def _arrow(dr, p, q, col, w):
        dr.line([p, q], fill=col, width=w)
        a = math.atan2(q[1] - p[1], q[0] - p[0])
        h = 12
        dr.polygon([q, (q[0] - h * math.cos(a - 0.45), q[1] - h * math.sin(a - 0.45)), (q[0] - h * math.cos(a + 0.45), q[1] - h * math.sin(a + 0.45))], fill=col)

    def phase_at(self, t):
        if t < self.phases[0][1]:
            return "IDLE (balance stand)"
        cur = self.phases[0][0]
        for n, a in self.phases:
            if t >= a:
                cur = n
        return cur

    # ── the table ─────────────────────────────────────────────────────────────────────────────────────────────────────────────
    def _table_static(self):
        from PIL import Image, ImageDraw
        Wt, H = self.Wt, self.H
        im = Image.new("RGB", (Wt, H), hex_rgb(rf.SURFACE))
        dr = ImageDraw.Draw(im)
        ink, ink2, grid = hex_rgb(rf.INK), hex_rgb(rf.INK2), hex_rgb(rf.GRID)
        dr.line([0, 6, 0, H - 6], fill=grid, width=2)
        rec = self.D["record"]
        dr.text((18, 8), f"The record: {rec.get('result', '?')}  ·  walk {rec.get('walk')}, balance {rec.get('balance')}", font=self.f_h, fill=ink)
        # left: the phases
        x0, y = 18, 42
        self.ph_x = (x0, 18 + 392)
        dr.text((x0, y), "phase", font=self.f_tb, fill=ink)
        dr.text((x0 + 262, y), "t (s)", font=self.f_tb, fill=ink)
        dr.text((x0 + 330, y), "dur", font=self.f_tb, fill=ink)
        y += 30
        self.row_y = []
        for n, a, d, note in self.rows:
            self.row_y.append(y)
            y += 27 if not note else 44
        self.ph_note_y = y + 4
        dr.text((x0, self.ph_note_y), f"t = s since the walk switch; HOME at t {self.t_home:+.2f}", font=self.f_s, fill=ink2)
        # right: the numbers
        xr, y = 18 + 418, 42
        er, fe = rec.get("err_at_switch") or {}, rec.get("final_err") or {}
        acc = self.accept
        lm = self.loops

        def line(txt, f=None, col=None, dy=26):
            nonlocal y
            dr.text((xr, y), txt, font=f or self.f_t, fill=col or ink)
            y += dy
        line("Distance walked", self.f_tb, dy=25)
        line(f"  {self.path_len:.2f} m localiser path (raw poses)", dy=23)
        if rec.get("path_m") is not None:
            line(f"  {rec['path_m']:.2f} m DecisionModule (filtered pose)", dy=23)
        line(f"  {self.straight:.2f} m start to W, straight", dy=29)
        line(f"At the balance request (t {self.t_req:+.2f})" if self.t_req is not None else "At the balance request", self.f_tb, dy=25)
        line(f"  along {er.get('along_m', float('nan')):+.3f}  lat {er.get('lateral_m', float('nan')):+.3f} m", dy=23)
        line(f"  heading {er.get('heading_deg', float('nan')):+.1f}°", dy=29)
        line(f"At READY (t {self.t_ready:+.2f})" if self.t_ready is not None else "At READY", self.f_tb, dy=25)
        line(f"  along {fe.get('along_m', float('nan')):+.3f}  lat {fe.get('lateral_m', float('nan')):+.3f} m", dy=23)
        line(f"  heading {fe.get('heading_deg', float('nan')):+.1f}°", dy=23)
        if acc[0] is not None:
            line(f"  accepted within {acc[0]:.2f} m / {acc[1]:g}°", col=ink2, dy=29)
        line("On the walk (IMU, absolute)", self.f_tb, dy=25)
        line(f"  max |roll| {self.maxlean[0]:.1f}°   max |pitch| {self.maxlean[1]:.1f}°", dy=23)
        line(f"  1 s means: |roll| {self.maxlean[3]:.1f}°   |pitch| {self.maxlean[4]:.1f}°", dy=29)
        hm, en = lm.get("homing"), lm.get("engaged")
        line("Bridge loop mean (1 Hz lines)", self.f_tb, dy=25)
        line(f"  {hm[0]:.2f} ms homing, {en[0]:.2f} ms engaged" if hm[0] is not None and en[0] is not None else "  —", dy=29)
        # the sims' scores: a small table at the bottom right
        if self.scores:                                   # the sims' scores: under the phases, left column
            ys = self.ph_note_y + 40
            cols = (x0 + 150, x0 + 222, x0 + 306)
            dr.text((x0, ys), "sim vs robot", font=self.f_tb, fill=ink)
            for cx, h in zip(cols, ("J", "roll r", "pitch r")):
                dr.text((cx, ys), h, font=self.f_tb, fill=ink)
            ys += 28
            for lab, rgb, o in self.scores:
                dr.rectangle([x0, ys + 8, x0 + 16, ys + 16], fill=rgb)
                dr.text((x0 + 24, ys), lab, font=self.f_t, fill=ink)
                for cx, v in zip(cols, (f"{o['J']:.2f}", f"{o.get('r_roll', float('nan')):+.2f}", f"{o.get('r_pitch', float('nan')):+.2f}")):
                    dr.text((cx, ys), v, font=self.f_m, fill=ink)
                ys += 26
            dr.text((x0, ys + 2), "J: closed-loop fidelity score (lower = closer)", font=self.f_s, fill=ink2)
        self.table_bg = np.asarray(im)
        self.table_bottom = y

    def _table_frame(self, t):
        from PIL import Image, ImageDraw
        im = Image.fromarray(self.table_bg.copy())
        dr = ImageDraw.Draw(im)
        ink, ink2 = hex_rgb(rf.INK), hex_rgb(rf.INK2)
        cur = None
        for i, (n, a, d, note) in enumerate(self.rows):
            if t >= a:
                cur = i
        x0, x1 = self.ph_x
        for i, (n, a, d, note) in enumerate(self.rows):
            y = self.row_y[i]
            past = cur is not None and i < cur
            if i == cur:
                dr.rounded_rectangle([x0 - 8, y - 2, x1 - 8, y + (24 if not note else 42)], radius=6, fill=(226, 224, 218))
            col = ink2 if past else ink
            if cur is None or i > cur:
                col = (150, 149, 145)
            dr.text((x0, y), n, font=self.f_tb if i == cur else self.f_t, fill=col)
            dr.text((x0 + 245, y), f"{a:+6.2f}", font=self.f_m, fill=col)
            dr.text((x0 + 322, y), "" if d is None else f"{d:5.2f}", font=self.f_m, fill=col)
            if note:
                dr.text((x0 + 14, y + 22), note, font=self.f_s, fill=col)
        return np.asarray(im)

    def frame(self, t):
        out = np.empty((self.H, self.W, 3), np.uint8)
        out[:, :self.Wm] = self._map_frame(t)
        out[:, self.Wm:] = self._table_frame(t)
        return out

    def summary(self):
        """the numbers the row shows, for the render log"""
        rec = self.D["record"]
        return {"t_home": round(self.t_home, 3), "t_req": self.t_req, "t_ready": self.t_ready, "anchor": self.anchor, "path_m": round(self.path_len, 3),
                "path_m_decision": rec.get("path_m"), "straight_m": round(self.straight, 3), "err_at_switch": rec.get("err_at_switch"),
                "final_err": rec.get("final_err"), "accept": self.accept, "max_lean_walk": self.maxlean, "loops": self.loops,
                "edge": self.edge, "extent": self.ext, "px_per_m": self.sc, "pcd_points": self.pcd_n,
                "sims_end": {s["label"]: [round(float(v), 3) for v in (*s["xy"][-1], math.degrees(s["yaw"][-1]))] for s in self.sims}}
