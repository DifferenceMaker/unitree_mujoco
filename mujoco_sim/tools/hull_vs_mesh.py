#!/usr/bin/env python3
"""hull_vs_mesh.py -- arm ~ torso clearance on the TRUE triangle meshes against MuJoCo's convex HULLS (2026-11-27, the balance exam's
arm-hit audit, results/BALANCE_EXAM_SPEC.md section 7). Offline, no rig; the frozen MJCF is only read.

MuJoCo collides a mesh geom as its convex hull: the torso's hull fills the concave flank next to the shoulder, so the shoulder roll
link "touches" the torso long before the real parts would. This tool places the STL meshes as MuJoCo loads them (FK of the arm pose)
and measures, per pose:
    hull  = MuJoCo's own contact distance between the hull geoms (geom_margin raised so a gap is reported, not only a penetration)
    true  = the smallest distance between the two triangle meshes: every link vertex against its 48 nearest torso triangles and every
            nearby torso vertex against the link's triangles (exact point-triangle distances; 0 = touching or intersecting)

    ~/Projects/robot_projects/venvs/plantfit/bin/python tools/hull_vs_mesh.py                 # the left shoulder roll swept 0 .. -0.40 rad
    ... tools/hull_vs_mesh.py --pose "-0.3708 -0.2527 -0.2157 -0.1641 0 -0.0021 0"           # one left-arm pose (7 joints)
Worked (2026-11-27): at rest the shoulder roll link is 5.4 mm from the torso hull and touches it after 0.10 rad of inward roll; the
true meshes are 17.3 mm apart and touch at about -0.36 rad (the joint limit is -0.38).
"""
import argparse
import os

import mujoco
import numpy as np
from scipy.spatial import cKDTree

H = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "unitree_robots", "h1_2"))
BODY = "h1_2_comx06_armature_hand790.xml"
ARM = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw"]
REST = [0.4, 0.0, 0.0, 0.3, 0.0, 0.0, 0.0]
LINKS = ["left_shoulder_roll_link", "left_shoulder_yaw_link", "left_elbow_link"]


def pt_tri(P, A, B, C):
    """distances from points P [n, 1, 3] to triangles A / B / C [n, k, 3] -> [n, k] (Ericson, Real-Time Collision Detection 5.1.5)"""
    ab, ac, ap = B - A, C - A, P - A
    d1, d2 = (ab * ap).sum(-1), (ac * ap).sum(-1)
    bp, cp = P - B, P - C
    d3, d4 = (ab * bp).sum(-1), (ac * bp).sum(-1)
    d5, d6 = (ab * cp).sum(-1), (ac * cp).sum(-1)
    vc, vb, va = d1 * d4 - d3 * d2, d5 * d2 - d1 * d6, d3 * d6 - d5 * d4
    sd = lambda x: np.where(np.abs(x) < 1e-18, 1e-18, x)
    den = sd(va + vb + vc)
    Q = A + ab * (vb / den)[..., None] + ac * (vc / den)[..., None]                       # inside the face
    sh = np.broadcast_shapes(Q.shape, A.shape)
    Q = np.broadcast_to(Q, sh).copy()

    def put(mask, X):
        Q[mask] = np.broadcast_to(X, sh)[mask]
    put((va <= 0) & ((d4 - d3) >= 0) & ((d5 - d6) >= 0), B + (C - B) * ((d4 - d3) / sd((d4 - d3) + (d5 - d6)))[..., None])   # edge BC
    put((vb <= 0) & (d2 >= 0) & (d6 <= 0), A + ac * (d2 / sd(d2 - d6))[..., None])                                         # edge AC
    put((vc <= 0) & (d1 >= 0) & (d3 <= 0), A + ab * (d1 / sd(d1 - d3))[..., None])                                         # edge AB
    put((d6 >= 0) & (d5 <= d6), C)
    put((d3 >= 0) & (d4 <= d3), B)
    put((d1 <= 0) & (d2 <= 0), A)
    return np.linalg.norm(P - Q, axis=-1)


class Robot:
    def __init__(self):
        self.m = mujoco.MjModel.from_xml_path(os.path.join(H, BODY))
        self.m.geom_margin[:] = 0.05                                                     # the hull contact reports gaps up to 5 cm
        self.d = mujoco.MjData(self.m)
        self.qa = [int(self.m.joint(f"left_{n}_joint").qposadr[0]) for n in ARM]
        self.geom = {b: next(g for g in range(self.m.ngeom) if self.m.geom_bodyid[g] == self.m.body(b).id
                             and self.m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and self.m.geom_contype[g] != 0)
                     for b in ["torso_link"] + LINKS}

    def place(self, q7):
        d = self.d
        d.qpos[:] = 0.0; d.qpos[2] = 1.0; d.qpos[3] = 1.0
        for a, v in zip(self.qa, q7): d.qpos[a] = v
        mujoco.mj_forward(self.m, d)

    def mesh(self, body):
        """the body's collision mesh in the world: (vertices [n, 3], triangles [m, 3, 3])"""
        g = self.geom[body]; mid = self.m.geom_dataid[g]
        v = self.m.mesh_vert[self.m.mesh_vertadr[mid]:self.m.mesh_vertadr[mid] + self.m.mesh_vertnum[mid]]
        f = self.m.mesh_face[self.m.mesh_faceadr[mid]:self.m.mesh_faceadr[mid] + self.m.mesh_facenum[mid]]
        w = v @ self.d.geom_xmat[g].reshape(3, 3).T + self.d.geom_xpos[g]
        return w, w[f]

    def hull_gap(self, body):
        mujoco.mj_collision(self.m, self.d)
        t, b = self.m.body("torso_link").id, self.m.body(body).id
        ds = [c.dist for c in self.d.contact[:self.d.ncon] if {int(self.m.geom_bodyid[c.geom1]), int(self.m.geom_bodyid[c.geom2])} == {t, b}]
        return min(ds) if ds else None


def true_gap(Pa, Ta, Pb, Tb, k=48):
    """the smallest distance between two triangle meshes (vertices Pa / Pb, triangles Ta / Tb), only near each other"""
    best = 9.0
    for P, Tt, Pv in ((Pa, Tb, Pb), (Pb, Ta, Pa)):
        lo, hi = Pv.min(0) - 0.03, Pv.max(0) + 0.03                                      # the points near the other mesh
        P = P[np.all((P >= lo) & (P <= hi), axis=1)]
        if not len(P):
            continue
        _, idx = cKDTree(Tt.mean(1)).query(P, k=min(k, len(Tt)))
        T = Tt[np.atleast_2d(idx)]
        best = min(best, float(pt_tri(P[:, None, :], T[:, :, 0], T[:, :, 1], T[:, :, 2]).min()))
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pose", help="7 left-arm joints (SDK order); default: the shoulder roll swept from rest")
    a = ap.parse_args()
    R = Robot()
    poses = ([("pose", [float(x) for x in a.pose.split()])] if a.pose else
             [(f"roll {r:+.2f}", [REST[0], r] + REST[2:]) for r in np.round(np.arange(0.0, -0.4001, -0.02), 3)])
    for name, q in poses:
        R.place(q)
        Pt, Tt = R.mesh("torso_link")
        line = f"{name:10s}"
        for body in (LINKS if a.pose else LINKS[:1]):
            Pl, Tl = R.mesh(body)
            hg = R.hull_gap(body)
            line += f"  {body.replace('left_', '').replace('_link', '')}: hull {'%6.2f' % (hg * 1000) if hg is not None else '  >50'} mm, true {true_gap(Pl, Tl, Pt, Tt) * 1000:6.2f} mm"
        print(line, flush=True)


if __name__ == "__main__":
    main()
