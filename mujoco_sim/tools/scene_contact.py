#!/usr/bin/env python3
"""scene_contact.py <scene.xml> <mode> -- a CONTACT VARIANT of a rig scene (2026-11-27, the balance exam's quiet-stand creep).

Writes unitree_robots/h1_2/<scene minus .xml>_c<mode>.xml next to the scene (never edits it) and prints its file name. The variant is
the scene with one <option> line added; the body, the floor and every geom stay as they are.

    elliptic   <option cone="elliptic" impratio="10"/>     friction cone as a true cone, friction 10x stiffer than the normal force's
    noslip     <option noslip_iterations="20"/>            a post-solve that removes the soft contact's slip (pyramidal cone kept)
    both       the two together

Why: MuJoCo's contact is soft. Under a steady sideways force F_t below the friction limit mu F_n the foot does not stick, it creeps at a
speed set by the constraint's regularisation (impratio 1 and the pyramidal cone = MuJoCo's defaults = the stock rig). PhysX (the
training sim) holds a foot under static friction. A balance policy that stands with a steady push between its feet (a wide stance
pushes the feet outward) therefore slides in the rig and not in training.
"""
import os
import re
import sys

H = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "unitree_robots", "h1_2"))
OPT = {"elliptic": '<option cone="elliptic" impratio="10"/>',
       "noslip": '<option noslip_iterations="20"/>',
       "both": '<option cone="elliptic" impratio="10" noslip_iterations="20"/>'}

scene, mode = os.path.basename(sys.argv[1]), sys.argv[2]
if mode not in OPT:
    sys.exit(f"scene_contact: mode {mode!r} not in {sorted(OPT)}")
s = open(os.path.join(H, scene)).read()
if "<option" in s:
    sys.exit(f"scene_contact: {scene} already has an <option> element (merge by hand)")
s, n = re.subn(r"(<mujoco[^>]*>)", r"\1\n  " + OPT[mode].replace("\\", "\\\\") + "  <!-- scene_contact.py " + mode + " -->", s, count=1)
if n != 1:
    sys.exit(f"scene_contact: no <mujoco> element in {scene}")
out = scene[:-4] + f"_c{mode}.xml"
tmp = os.path.join(H, f".{out}.{os.getpid()}.tmp")
open(tmp, "w").write(s)
os.replace(tmp, os.path.join(H, out))
print(out)
