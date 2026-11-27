#!/usr/bin/env python3
"""balance_exam_plant.py <plant.json> <variant tag> <cap> -- a fitted plant vector (tools/plant_fit_cl.py) -> the rig's plant variables,
one KEY=VALUE per line, for tools/balance_exam.sh --plant (2026-11-27). Writes the scene variant (tools/plant_variant.py) and maps
plant_fit_cl.rig_args' replay arguments to the launcher's environment, the same mapping as tools/replay_run.sh:
  LOCOSW_SCENE, SIM_LOCKSTEP_ACT_DELAY_FRAMES (2 ms frames), BRIDGE_TAU_CAP_FRAC, SIM_GEAR_LOSS, SIM_GEAR_STICTION, SIM_FLEX, SIM_PLAY,
  SIM_GAIN, and ENC = the 27 encoder offsets (the driver sends them to the sim's stdin)."""
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import plant_fit_cl as F

p = F.load_params(sys.argv[1])
pv, rr = F.rig_args(p, sys.argv[2], float(sys.argv[3]))
scene = subprocess.run([sys.executable, os.path.join(HERE, "plant_variant.py")] + pv, capture_output=True, text=True, check=True).stdout.split()[0]
a = dict(zip(rr[0::2], rr[1::2]))
print("LOCOSW_SCENE=" + scene)
for flag, var in (("--delay", "SIM_LOCKSTEP_ACT_DELAY_FRAMES"), ("--cap", "BRIDGE_TAU_CAP_FRAC"), ("--gear", "SIM_GEAR_LOSS"),
                  ("--stiction", "SIM_GEAR_STICTION"), ("--flex", "SIM_FLEX"), ("--play", "SIM_PLAY"), ("--gain", "SIM_GAIN"), ("--enc", "ENC")):
    if flag in a:
        print(f"{var}={a[flag]}")
