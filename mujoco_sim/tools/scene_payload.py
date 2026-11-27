#!/usr/bin/env python3
"""scene_payload.py <scene.xml> <kg> -- a PAYLOAD VARIANT of a rig scene for the balance exam's B2 (2026-11-27; results/BALANCE_EXAM_SPEC.md).

Writes two new files next to the scene (never edits either):
    unitree_robots/h1_2/<included body minus .xml>_pay<NNN>.xml  the scene's robot body with a static mass in each hand
    unitree_robots/h1_2/<scene minus .xml>_pay<NNN>.xml          the scene, including that body
and prints the scene's file name. NNN = the mass in hundredths of a kg (0.25 kg -> pay025, 1.0 kg -> pay100). Composable: the scene may be the
stock desk scene or a plant variant (tools/plant_variant.py); tools/scene_contact.py then takes this file (it adds an <option> only).

The mass: a body "<side>_payload" under each <side>_wrist_yaw_link, PAYLOAD_X m along the hand from the wrist yaw joint (the hand's own
centre of mass sits at 0.125 m: the payload is held a little further out, in the fingers), a solid 6 cm sphere's inertia, no geom (no
contact, invisible). The arm controller's gravity feed-forward does not know it (the robot's would not either): the arm sags under it.
Worked: 1.0 kg at 0.15 m past the wrist with the arm straight forward (wrist 0.45 m from the shoulder) = 9.81 x 0.60 = 5.9 Nm more on
the shoulder pitch (limit 40 Nm) and 1.5 Nm on the wrist pitch (limit 19 Nm); the whole-body centre of mass moves 2 x 1.0 x 0.6 / 78 =
1.5 cm forward.
"""
import os
import re
import sys

H = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "unitree_robots", "h1_2"))
PAYLOAD_X = 0.15     # m along the wrist_yaw_link x axis (the hand points along +x)
R_SPHERE = 0.03      # m: the inertia of a solid sphere of this radius, 2/5 m r^2


def atomic(path, text):
    tmp = os.path.join(os.path.dirname(path), f".{os.path.basename(path)}.{os.getpid()}.tmp")
    open(tmp, "w").write(text)
    os.replace(tmp, path)


def main():
    scene, kg = os.path.basename(sys.argv[1]), float(sys.argv[2])
    if not 0.0 < kg <= 3.0:
        sys.exit(f"scene_payload: {kg} kg outside (0, 3]")
    tag = f"pay{int(round(kg * 100)):03d}"
    s = open(os.path.join(H, scene)).read()
    inc = re.findall(r'<include file="([^"]+)"', s)
    if len(inc) != 1:
        sys.exit(f"scene_payload: {scene} includes {len(inc)} files (want exactly the robot body)")
    body = inc[0]
    b = open(os.path.join(H, body)).read()
    I = 0.4 * kg * R_SPHERE ** 2
    for side in ("left", "right"):
        pat = re.compile(r'(<body name="' + side + r'_wrist_yaw_link"[^>]*>)')
        if len(pat.findall(b)) != 1:
            sys.exit(f"scene_payload: {side}_wrist_yaw_link not found exactly once in {body}")
        add = (f'\n                      <body name="{side}_payload" pos="{PAYLOAD_X} 0 0">  <!-- scene_payload.py {kg:g} kg -->'
               f'\n                        <inertial pos="0 0 0" mass="{kg:g}" diaginertia="{I:.6g} {I:.6g} {I:.6g}"/>'
               f'\n                      </body>')
        b = pat.sub(lambda m: m.group(1) + add, b, count=1)
    bout = body[:-4] + f"_{tag}.xml"
    sout = scene[:-4] + f"_{tag}.xml"
    atomic(os.path.join(H, bout), b)
    atomic(os.path.join(H, sout), s.replace(f'<include file="{body}"', f'<include file="{bout}"'))
    print(sout)


if __name__ == "__main__":
    main()
