#!/usr/bin/env python3
"""r2s_launcher.py -- (re)build the PATCHED COPIES of the rig launchers for real2sim plant variants (tools/replay_run.sh --scene / --delay /
--cap, 2026-11-25): mujoco_sim/.r2s_loco_switch.sh and .r2s_homing.sh, from the current run_mujoco_loco_switch.sh / run_mujoco_homing.sh.

The exam's launchers pick the sim's scene by rewriting simulate/config.yaml, one file shared by every rig on this PC: a variant scene
launched while an exam rig starts could reach the exam's sim (memory: sim-rig-plant-variant-leak). The copy differs in three places only:
  1. it does not write config.yaml;            2. it passes the scene to the sim itself (unitree_mujoco -s <scene>, which overrides the yaml);
  3. it forwards BRIDGE_TAU_CAP_FRAC to the container when set (the Bridge already reads it; the exam launcher does not forward it);
  4. R2S_MJ_BIN picks another sim binary (tools/r2s_sim_build.sh: the copy with the load-dependent gear loss).
Every patch must hit exactly once, else this exits non-zero and nothing is launched (the original changed: look before trusting it)."""
import os
import sys

SIM = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
PATCH = {
    "run_mujoco_loco_switch.sh": (".r2s_loco_switch.sh", [
        ('''if ! grep -qE "robot_scene: \\"$SCENE\\"" "$MUJOCO/simulate/config.yaml"; then
  sed -i "s/robot_scene: \\"[^\\"]*\\"/robot_scene: \\"$SCENE\\"/" "$MUJOCO/simulate/config.yaml"
fi''', ''': # r2s copy: the scene goes to the sim with -s, simulate/config.yaml is not written'''),
        ('''"$MJ_BIN" -r h1_2 -i "$SDK_DOM" -n lo <''', '''"$MJ_BIN" -r h1_2 -i "$SDK_DOM" -n lo -s "$SCENE" <'''),
        ('''MJ_BIN="$MUJOCO/simulate/build/unitree_mujoco"''', '''MJ_BIN="${R2S_MJ_BIN:-$MUJOCO/simulate/build/unitree_mujoco}"'''),
        ('''-e BRIDGE_LOCKSTEP="$LOCKSTEP"''', '''${BRIDGE_TAU_CAP_FRAC:+-e BRIDGE_TAU_CAP_FRAC="$BRIDGE_TAU_CAP_FRAC"} -e BRIDGE_LOCKSTEP="$LOCKSTEP"'''),
    ]),
    "run_mujoco_homing.sh": (".r2s_homing.sh", [
        ('''exec bash "$SIM/run_mujoco_loco_switch.sh" --desk''', '''exec bash "$SIM/.r2s_loco_switch.sh" --desk'''),
    ]),
}
for src, (dst, patches) in PATCH.items():
    s = open(os.path.join(SIM, src)).read()
    for old, new in patches:
        if s.count(old) != 1: sys.exit(f"r2s_launcher: patch target found {s.count(old)}x in {src}: {old[:60]!r}")
        s = s.replace(old, new)
    tmp = os.path.join(SIM, f"{dst}.{os.getpid()}.tmp")
    open(tmp, "w").write(s); os.chmod(tmp, 0o755); os.replace(tmp, os.path.join(SIM, dst))   # atomic: parallel replays rebuild the same text
