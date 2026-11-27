#!/usr/bin/env bash
# balance_exam.sh -- the BALANCE exam's manipulation blocks on one lock-step rig (2026-11-27; results/BALANCE_EXAM_SPEC.md).
#   bash tools/balance_exam.sh <balance policy> [--blocks "B0 B1 B1w B3"] [--instance 60] [--tag NAME] [--walk NAME] [--start "-3 0 0"]
#                              [--plant results/plant_fit_cl_H.json] [--cap 1.0]
# --plant = a fitted plant vector of tools/plant_fit_cl.py (B7, the robot-like sim): its scene variant, wire delay, gear loss, flex,
#   play, motor gains and encoder offsets, through the PATCHED COPY of the launchers exactly as tools/replay_run.sh does it (the
#   exam's own launchers and simulate/config.yaml are not touched); --cap = the Bridge's torque cap fraction there (the robot: 1.0).
# The balance policy stands; the commander plays the fixed arm-motion list (results/balance_exam_targets_v1.json), one block per plan
# line ("reach X Y YAW BLOCK", every block from the standing snapshot); tools/balance_exam_score.py scores each block at the commanded
# hand point:  d(t) = | T(t) h(t) - T(t0) h(t) |,  score = 10 * clip(1 - (d - 2) / 18, 0, 1).
# Code = the worktree with the commander's reach player (ASPIRED, default Aspired_Robot_Project-balexam: NOT the exam's frozen
# Aspired_Robot_Project-homing). Deterministic like Exam #3 (LOCKSTEP_DET, the plan queued at start-up, arm gravity ff on), on a
# NUMBERED instance (default 60: the walk exam uses 1..13, the plant fit 40..59). The walk policy only fills the rig's walk slot
# (the rig starts on it; the first block switches to the balance policy) -- it never walks here.
# Output: logs/balance_exam/<tag>/ = plan.txt, rig.log, reach_<block>.json (the raw record), score_<block>.json / .txt, summary.json.
# Never while tools/exam.sh runs (the walk exam takes the machine's rigs).
set -uo pipefail
SIM="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPOS="${REPOS:-$HOME/Projects/robot_projects/repos}"; export ASPIRED="${ASPIRED:-$REPOS/Aspired_Robot_Project-balexam}"
PY="${PY:-$HOME/Projects/robot_projects/venvs/plantfit/bin/python}"
BAL="${1:-}"; [[ -n "$BAL" ]] || { sed -n '2,12p' "$0"; exit 1; }; shift
BLOCKS="B0 B1 B1w B3"; K=60; TAG=""; WALK="lm7p_enc_best"; START="-3 0 0"; PLANT=""; CAP="1.0"
while [[ $# -gt 0 ]]; do case "$1" in --blocks) BLOCKS="$2"; shift 2;; --instance) K="$2"; shift 2;; --tag) TAG="$2"; shift 2;;
  --walk) WALK="$2"; shift 2;; --start) START="$2"; shift 2;; --plant) PLANT="$2"; shift 2;; --cap) CAP="$2"; shift 2;; *) echo "unknown argument $1"; exit 1;; esac; done
for p in "$WALK" "$BAL"; do [[ -f "$ASPIRED/MovementModule/policy/$p/policy.onnx" ]] || { echo "FATAL: policy '$p' is not vendored in $ASPIRED/MovementModule/policy"; exit 2; }; done
pgrep -f '[t]ools/exam[.]sh' >/dev/null && { echo "FATAL: tools/exam.sh is running"; exit 2; }
TAG="${TAG:-$BAL}"; OUT="$SIM/logs/balance_exam/$TAG"; mkdir -p "$OUT"; rm -f "$OUT"/reach_*.json "$OUT"/score_*
export LOCOSW_INSTANCE="$K"
SFX="_$K"; JL="$SIM/logs/reach$SFX.jsonl"; RD="$SIM/logs/reach$SFX"; L="$SIM/logs/stack_locosw_latest$SFX.log"
: > "$OUT/plan.txt"; for b in $BLOCKS; do echo "reach $START $b" >> "$OUT/plan.txt"; done
NB=$(wc -w <<< "$BLOCKS")
# the blocks' sim time: the list's own durations + per block the pre-stand, the switch / reset and the gap; the first item starts at sim 40 s
DUR=$("$PY" - "$SIM/results/balance_exam_targets_v1.json" $BLOCKS <<'PYEOF'
import json, sys
T = json.load(open(sys.argv[1]))["tests"]
print(int(40 + sum((60.0 if b == "B0" else sum(i["move_s"] + i["hold_s"] for i in T[b])) + 12.0 for b in sys.argv[2:])))
PYEOF
) || exit 2
LAUNCH="run_mujoco_homing.sh"; PLANT_ENV=(); ENCW=""; FIFO="$SIM/logs/.sim_stdin$SFX"
if [[ -n "$PLANT" ]]; then
  # the plant vector -> the scene variant (tools/plant_variant.py) + the rig's plant variables, one KEY=VALUE per line
  (cd "$SIM" && "$PY" tools/balance_exam_plant.py "$PLANT" "bx$(tr -cd 'A-Za-z0-9' <<< "$TAG")" "$CAP" > "$OUT/plant.env") \
    || { echo "FATAL: the plant variant failed ($OUT/plant.env)"; exit 2; }
  while IFS= read -r l; do [[ "$l" == ENC=* ]] && ENCW="${l#ENC=}" || PLANT_ENV+=("$l"); done < "$OUT/plant.env"
  B="$SIM/../simulate_r2s/build/unitree_mujoco"; [[ -x "$B" ]] || { echo "FATAL: $B missing (tools/r2s_sim_build.sh)"; exit 2; }
  PLANT_ENV+=(R2S_MJ_BIN="$B"); python3 "$SIM/tools/r2s_launcher.py" || exit 2; LAUNCH=".r2s_homing.sh"
  echo ">>> PLANT VARIANT ACTIVE ($PLANT): ${PLANT_ENV[*]} enc ${ENCW:0:40}..."
fi
bash "$SIM/run_mujoco_homing.sh" stop >/dev/null 2>&1; sleep 1
rm -rf "$RD"; touch "$JL"; n0=$(wc -l < "$JL"); link0="$(readlink "$L" 2>/dev/null)"
echo ">>> balance exam $TAG: $BAL, blocks $BLOCKS, about $DUR s of sim time, instance $K, code $ASPIRED"
(cd "$SIM" && LOCKSTEP_DET=1 LOCKSTEP_DET_FF=1 HOMING_TEST_RESET=1 HOMING_PLAN_FILE="/unitree_mujoco/mujoco_sim/logs/balance_exam/$TAG/plan.txt" \
   HOMING_WALK="$WALK" HOMING_BALANCE="$BAL" LOCOSW_LOCKSTEP=1 HOMING_SEED=1 METRICS=0 env "${PLANT_ENV[@]}" bash "$LAUNCH" > "$OUT/rig.log" 2>&1 &)
for i in $(seq 1 60); do [[ "$(readlink "$L" 2>/dev/null)" != "$link0" ]] && break; sleep 1; done
if [[ -n "$ENCW" ]]; then   # the fitted encoder offsets, before the first block (the balance policy stands on the miscalibrated robot too)
  for i in $(seq 1 60); do [[ -p "$FIFO" ]] && pgrep -x unitree_mujoco >/dev/null && break; sleep 0.5; done
  sleep 2; echo "enc $ENCW" > "$FIFO"; echo ">>> sent to the sim: enc ${ENCW:0:60}..."
fi
TO=$((180 + DUR * 3))                                   # wall seconds: a lock-step rig runs at 0.5 .. 3 x real time
for i in $(seq 1 $((TO * 2))); do
  [[ $(( $(wc -l < "$JL") - n0 )) -ge $NB ]] && break
  grep -q "sim died" "$OUT/rig.log" 2>/dev/null && { echo "!! the sim died (rig.log)"; break; }
  sleep 0.5
done
got=$(( $(wc -l < "$JL") - n0 )); rc=0
[[ $got -ge $NB ]] || { echo "!! $got of $NB block records within $TO s"; rc=3; }
tail -n "$got" "$JL" > "$OUT/records.jsonl"
bash "$SIM/run_mujoco_homing.sh" stop >/dev/null 2>&1
cp "$L" "$OUT/stack.log" 2>/dev/null
for b in $BLOCKS; do
  if [[ -f "$RD/reach_$b.json" ]]; then
    cp "$RD/reach_$b.json" "$OUT/"
    (cd "$SIM" && "$PY" tools/balance_exam_score.py "$OUT/reach_$b.json" --json "$OUT/score_$b.json" > "$OUT/score_$b.txt" 2>&1) || { echo "!! scoring $b failed (score_$b.txt)"; rc=4; }
    tail -1 "$OUT/score_$b.txt"
  else echo "!! $b: no raw record ($(grep -a "\"test\": \"$b\"" "$OUT/records.jsonl" | head -c 200))"; rc=3; fi
done
"$PY" - "$OUT" "$BAL" $BLOCKS <<'PYEOF'
import json, os, sys
out, bal, blocks = sys.argv[1], sys.argv[2], sys.argv[3:]
S = {"balance": bal, "blocks": {}}
for b in blocks:
    f = os.path.join(out, f"score_{b}.json")
    if os.path.exists(f):
        d = json.load(open(f)); S["blocks"][b] = dict(d["summary"], result=d["result"], fell=d["fell"])
json.dump(S, open(os.path.join(out, "summary.json"), "w"), indent=1)
PYEOF
echo ">>> $OUT"; exit $rc
