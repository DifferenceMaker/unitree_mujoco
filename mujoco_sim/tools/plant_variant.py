#!/usr/bin/env python3
"""plant_variant.py <tag> [--fric SPEC] [--damp SPEC] [--effort SPEC] -- a PLANT VARIANT of the H1-2 rig model for real2sim replays (2026-11-25).

Writes two new files next to the rig's own model (never edits it):
    unitree_robots/h1_2/h1_2_comx06_armature_hand790_r2s_<tag>.xml      the body, with per-joint frictionloss / damping / effort range
    unitree_robots/h1_2/scene_comx06_armature_hand790_r2s_<tag>_desk.xml  the desk scene including that body
and prints the scene's file name (what tools/replay_run.sh --scene takes).

SPEC = comma list of <group>=<value>; group = a joint name without its side (hip_yaw, hip_pitch, hip_roll, knee, ankle_pitch, ankle_roll,
torso), a side-specific name (left_hip_roll), or a shorthand: hips (yaw, pitch, roll), ankles, legs (all 12). Later entries win.
    --fric hips=6,knee=3,ankles=1.5     Coulomb friction (MuJoCo frictionloss, Nm): a constant torque against the joint's motion
    --damp hip_roll=5                   viscous damping (Nm s/rad), REPLACES the model's 1
    --effort hip_roll=120               actuatorfrcrange +-value (Nm)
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
    a = ap.parse_args()
    if not re.fullmatch(r"[A-Za-z0-9]+", a.tag): sys.exit("tag: letters and digits only")
    edits = {"frictionloss": parse(a.fric), "damping": parse(a.damp), "actuatorfrcrange": parse(a.effort)}
    body = open(os.path.join(H, BODY)).read()
    hit = set()
    def joint(m):
        line, name = m.group(0), m.group(1)
        for attr, table in edits.items():
            if name not in table: continue
            val = f"{table[name]:g}" if attr != "actuatorfrcrange" else f"-{table[name]:g} {table[name]:g}"
            line = re.sub(rf' {attr}="[^"]*"', "", line)                 # drop an existing value, then add ours before the tag closes
            line = line[:-2] + f' {attr}="{val}"/>'
            hit.add((name, attr))
        return line
    body = re.sub(r'<joint name="([a-z_]+_joint)"[^>]*/>', joint, body)
    want = {(n, attr) for attr, table in edits.items() for n in table}
    if want - hit: sys.exit(f"not found in {BODY}: {sorted(want - hit)}")
    body = body.replace('<mujoco model="', f'<mujoco model="r2s {a.tag} ', 1)
    bname = BODY.replace(".xml", f"_r2s_{a.tag}.xml"); sname = SCENE.replace("_desk.xml", f"_r2s_{a.tag}_desk.xml")
    scene = open(os.path.join(H, SCENE)).read()
    if scene.count(f'<include file="{BODY}"') != 1: sys.exit("scene include not found")
    scene = scene.replace(f'<include file="{BODY}"', f'<include file="{bname}"')
    for name, text in ((bname, body), (sname, scene)):
        tmp = os.path.join(H, name + f".{os.getpid()}.tmp")
        open(tmp, "w").write(text); os.replace(tmp, os.path.join(H, name))    # atomic: parallel replays may ask for the same variant
    print(sname)
    print(f"# {a.tag}: " + "; ".join(f"{attr} " + ", ".join(f"{n[:-6]}={v:g}" for n, v in sorted(t.items())) for attr, t in edits.items() if t), file=sys.stderr)


if __name__ == "__main__":
    main()
