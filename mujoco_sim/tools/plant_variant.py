#!/usr/bin/env python3
"""plant_variant.py <tag> [--fric SPEC] [--damp SPEC] [--effort SPEC] [--armature-scale SPEC] [--torso-com DX,DY] [--foot-mu MU]
[--contact-tc TC] -- a PLANT VARIANT of the H1-2 rig model for real2sim replays (2026-11-25).

Writes two new files next to the rig's own model (never edits it):
    unitree_robots/h1_2/h1_2_comx06_armature_hand790_r2s_<tag>.xml      the body, with per-joint frictionloss / damping / effort range
    unitree_robots/h1_2/scene_comx06_armature_hand790_r2s_<tag>_desk.xml  the desk scene including that body
and prints the scene's file name (what tools/replay_run.sh --scene takes).

SPEC = comma list of <group>=<value>; group = a joint name without its side (hip_yaw, hip_pitch, hip_roll, knee, ankle_pitch, ankle_roll,
torso), a side-specific name (left_hip_roll), or a shorthand: hips (yaw, pitch, roll), ankles, legs (all 12). Later entries win.
    --fric hips=6,knee=3,ankles=1.5     Coulomb friction (MuJoCo frictionloss, Nm): a constant torque against the joint's motion
    --damp hip_roll=5                   viscous damping (Nm s/rad), REPLACES the model's 1
    --effort hip_roll=120               actuatorfrcrange +-value (Nm)
    --armature-scale legs=1.3           the joint's MJCF armature (rotor inertia) MULTIPLIED by the value
(the four below were added for tools/plant_fit.py's fitted plant, 2026-11-25 evening)
    --torso-com 0.01,-0.005             torso_link centre of mass moved by dx, dy (m; + = forward, left), mass and inertia unchanged
    --foot-mu 0.7                       foot-floor sliding friction: friction="mu 0.005 0.0001" on the floor AND both foot collision geoms
                                        (MuJoCo takes the larger of the two geoms' values, so both are set)
    --contact-tc 0.012                  foot-floor contact softness: solref="tc 1" on the floor and both foot collision geoms (stock 0.02)
MuJoCo's friction model at a joint:  tau_f = -F sign(dq) (as a constraint, so it also holds a resting joint up to F)  - b dq.
Worked: F 6 Nm, b 1 Nm s/rad, a hip swinging at 2 rad/s -> 6 + 2 = 8 Nm against the motion; the model's own value is 0.2 + 2 = 2.2 Nm.
"""
import argparse
import os
import re
import sys

H = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "unitree_robots", "h1_2"))
BODY, SCENE = "h1_2_comx06_armature_hand790.xml", "scene_comx06_armature_hand790_desk.xml"
LEG = ["hip_yaw", "hip_pitch", "hip_roll", "knee", "ankle_pitch", "ankle_roll"]
GROUPS = {"hips": LEG[:3], "ankles": LEG[4:], "legs": LEG}


def parse(spec):
    """'hips=6,left_knee=3' -> {full joint name: value}; later entries win"""
    out = {}
    for item in filter(None, (spec or "").split(",")):
        k, v = item.split("=")
        for g in GROUPS.get(k, [k]):
            names = [g] if g.startswith(("left_", "right_")) or g == "torso" else [f"left_{g}", f"right_{g}"]
            for n in names:
                out[f"{n}_joint"] = float(v)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tag"); ap.add_argument("--fric", default=""); ap.add_argument("--damp", default=""); ap.add_argument("--effort", default="")
    ap.add_argument("--armature-scale", default=""); ap.add_argument("--torso-com", default=""); ap.add_argument("--foot-mu", type=float, default=None)
    ap.add_argument("--contact-tc", type=float, default=None)
    ap.add_argument("--contact-dr", type=float, default=1.0, help="foot-floor contact damping ratio (solref's second number; 1 = critically damped, the stock value)")
    ap.add_argument("--mass", default="", help="legs=S,torso=S: the mass AND inertia of the 12 leg links / of torso_link multiplied by S (the link keeps its shape)")
    ap.add_argument("--imu-rp", default="", help="R,P rad: the torso IMU's mount rotation, R_reported = R_true Rx(R) Ry(P) (the imu site turned in the torso frame)")
    # 2026-11-30 night (tools/plant_fit_cl.py foot_tor / sole_dmin, sole_w): foot yaw slip and a soft sole; absent = the files as before
    ap.add_argument("--foot-tor", type=float, default=None, help="foot-floor TORSIONAL friction (the friction attribute's second number, stock 0.005); needs --foot-mu")
    ap.add_argument("--sole-solimp", default="", help="dmin,dmax,width,mid,power: solimp of the floor and both foot collision geoms (MuJoCo default 0.9,0.95,0.001,0.5,2)")
    # 2026-12-07 (gantry identification): MuJoCo's joint friction is a soft constraint: below a speed that grows as the joint's inertia
    # shrinks it acts as a viscous drag, so the light ankle (armature 0.011) creeps at 0.05 rad/s where the robot's sticks. A higher
    # impedance makes it hold: absent = the files as before
    ap.add_argument("--fric-imp", default="", help="SPEC of d in (0.9, 1): solimpfriction=\"d d 0.001 0.5 2\" on those joints (MuJoCo default 0.9 0.95 ...)")
    a = ap.parse_args()
    if not re.fullmatch(r"[A-Za-z0-9]+", a.tag): sys.exit("tag: letters and digits only")
    edits = {"frictionloss": parse(a.fric), "damping": parse(a.damp), "actuatorfrcrange": parse(a.effort), "armature": parse(a.armature_scale)}
    if a.fric_imp:
        edits["solimpfriction"] = parse(a.fric_imp)
    body = open(os.path.join(H, BODY)).read()
    hit = set()
    def joint(m):
        line, name = m.group(0), m.group(1)
        for attr, table in edits.items():
            if name not in table: continue
            if attr == "armature":                                       # a SCALE of the joint's own armature
                old = re.search(r' armature="([^"]*)"', line)
                if not old: sys.exit(f"{name}: no armature attribute to scale")
                val = f"{float(old.group(1)) * table[name]:.9g}"
            elif attr == "solimpfriction":
                if not 0.0 < table[name] < 1.0: sys.exit(f"--fric-imp {name}: d must be in (0, 1)")
                val = f"{table[name]:g} {max(table[name], 0.95):g} 0.001 0.5 2"
            else:
                val = f"{table[name]:g}" if attr != "actuatorfrcrange" else f"-{table[name]:g} {table[name]:g}"
            line = re.sub(rf' {attr}="[^"]*"', "", line)                 # drop an existing value, then add ours before the tag closes
            line = line[:-2] + f' {attr}="{val}"/>'
            hit.add((name, attr))
        return line
    body = re.sub(r'<joint name="([a-z_]+_joint)"[^>]*/>', joint, body)
    want = {(n, attr) for attr, table in edits.items() for n in table}
    if want - hit: sys.exit(f"not found in {BODY}: {sorted(want - hit)}")
    if a.torso_com:
        dx, dy = (float(v) for v in a.torso_com.split(","))
        pat = r'(<body name="torso_link">\s*<inertial pos=")([^"]*)(")'
        m = re.search(pat, body)
        if not m or len(re.findall(pat, body)) != 1: sys.exit("torso_link inertial not found exactly once")
        x, y, z = (float(v) for v in m.group(2).split())
        body = body[:m.start(2)] + f"{x + dx:.9g} {y + dy:.9g} {z:.9g}" + body[m.end(2):]
    if a.mass:
        # a mass error of a link group: mass and inertia scale together (the same shape, denser); the centre of mass stays
        for item in a.mass.split(","):
            grp, sc = item.split("="); sc = float(sc)
            names = {"legs": [f"{sd}_{j}_link" for sd in ("left", "right") for j in LEG], "torso": ["torso_link"]}[grp]
            for nm in names:
                m = re.search(rf'(<body name="{nm}"[^>]*>\s*<inertial [^>]*?)mass="([^"]*)" (diaginertia|fullinertia)="([^"]*)"', body)
                if not m: sys.exit(f"{nm}: inertial not found")
                body = (body[:m.start(2)] + f"{float(m.group(2)) * sc:.9g}" + body[m.end(2):m.start(4)]
                        + " ".join(f"{float(v) * sc:.9g}" for v in m.group(4).split()) + body[m.end(4):])
    if a.imu_rp:
        # the IMU's mount error: the sim reads quat / gyro / acc in the frame of the site "imu", so turning the site by Rx(r) Ry(p) in the
        # torso frame makes every IMU reading that of a sensor mounted crooked by that much (the policy then stands "level" on a tilt)
        import math
        r, p = (float(v) for v in a.imu_rp.split(","))
        q = (math.cos(r / 2) * math.cos(p / 2), math.sin(r / 2) * math.cos(p / 2), math.cos(r / 2) * math.sin(p / 2), math.sin(r / 2) * math.sin(p / 2))
        site = '<site name="imu" size="0.01" pos="-0.04452 -0.01891 0.27756"/>'
        if body.count(site) != 1: sys.exit("imu site not found exactly once")
        body = body.replace(site, site[:-2] + ' quat="' + " ".join(f"{v:.9g}" for v in q) + '"/>')
    foot = r'<geom type="mesh" rgba="0.1 0.1 0.1 1" mesh="(left|right)_ankle_roll_link"/>'
    tor = "0.005" if a.foot_tor is None else f"{a.foot_tor:g}"
    sol = (" solimp=\"" + " ".join(f"{float(v):g}" for v in a.sole_solimp.split(",")) + "\"") if a.sole_solimp else ""
    if a.sole_solimp and len(a.sole_solimp.split(",")) != 5: sys.exit("--sole-solimp needs 5 numbers")
    if a.foot_tor is not None and a.foot_mu is None: sys.exit("--foot-tor needs --foot-mu")
    if a.foot_mu is not None or a.contact_tc is not None or sol:
        if len(re.findall(foot, body)) != 2: sys.exit("the two foot collision geoms not found")
        extra = (f' friction="{a.foot_mu:g} {tor} 0.0001"' if a.foot_mu is not None else "") + (f' solref="{a.contact_tc:g} {a.contact_dr:g}"' if a.contact_tc is not None else "") + sol
        body = re.sub(foot, lambda m: m.group(0)[:-2] + extra + "/>", body)
    body = body.replace('<mujoco model="', f'<mujoco model="r2s {a.tag} ', 1)
    bname = BODY.replace(".xml", f"_r2s_{a.tag}.xml"); sname = SCENE.replace("_desk.xml", f"_r2s_{a.tag}_desk.xml")
    scene = open(os.path.join(H, SCENE)).read()
    if scene.count(f'<include file="{BODY}"') != 1: sys.exit("scene include not found")
    scene = scene.replace(f'<include file="{BODY}"', f'<include file="{bname}"')
    if a.foot_mu is not None or a.contact_tc is not None or sol:
        fl = '<geom name="floor" size="0 0 0.05" type="plane" material="groundplane" solref="0.02 1" />'
        if scene.count(fl) != 1: sys.exit("floor geom not found")
        scene = scene.replace(fl, '<geom name="floor" size="0 0 0.05" type="plane" material="groundplane"'
                              + (f' solref="{a.contact_tc:g} {a.contact_dr:g}"' if a.contact_tc is not None else ' solref="0.02 1"')
                              + (f' friction="{a.foot_mu:g} {tor} 0.0001"' if a.foot_mu is not None else "") + sol + " />")
    for name, text in ((bname, body), (sname, scene)):
        tmp = os.path.join(H, name + f".{os.getpid()}.tmp")
        open(tmp, "w").write(text); os.replace(tmp, os.path.join(H, name))    # atomic: parallel replays may ask for the same variant
    print(sname)
    print(f"# {a.tag}: " + "; ".join(f"{attr} " + ", ".join(f"{n[:-6]}={v:g}" for n, v in sorted(t.items())) for attr, t in edits.items() if t)
          + (f"; mass x {a.mass}" if a.mass else "") + (f"; torso com +({a.torso_com})" if a.torso_com else "") + (f"; foot mu {a.foot_mu:g}" if a.foot_mu is not None else "")
          + (f"; contact tc {a.contact_tc:g}" if a.contact_tc is not None else ""), file=sys.stderr)


if __name__ == "__main__":
    main()
