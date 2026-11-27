#!/usr/bin/env bash
# balance_exam.sh -- the BALANCE exam on lock-step rigs, one policy (2026-11-27; results/BALANCE_EXAM_SPEC.md).
#   bash tools/balance_exam.sh <balance policy> [--blocks "B0 B1 B1w B2 B3 B4 B5 B6"] [--instance 60] [--tag NAME] [--walk SLUG]
#        [--start "-3 0 0"] [--targets results/balance_exam_targets_v2.json] [--contact elliptic|none|noslip|both] [--payloads "0.25 0.5 0.75 1.0"]
#        [--plant results/plant_fit_cl_H.json] [--cap 1.0] [--ff 1] [--out DIR] [--b4-start "-10 0 0"]
# Blocks: B0 quiet stand, B1 reach grid, B1w wild swings, B3 sequence, B6 endurance ("reach X Y YAW <block>" plan lines), B4 pushes
#   ("bpush X Y YAW B4": 24 standing pushes + 8 during a held both-arm reach), B5 handover ("bho X Y YAW <v>" for v = fwd side turn comb
#   (walk -> balance after a 4 s walk, the switch requested in the step the command drops to zero = the teleop 'p' key), the same four
#   with "_hold" (1 s at zero first = the homing commander's arrival) and b2w (balance -> walk)), B2 payload (the B1 payload items with a
#   static mass in each hand: ONE EXTRA RIG LAUNCH PER --payloads LEVEL, in OUT/pay<NNN>/ (hundredths of a kg), after the main launch).
# --contact = the scene with MuJoCo's friction made stiff (tools/scene_contact.py), DEFAULT elliptic (elliptic cone + impratio 10; the
#   stock pyramidal soft contact lets a standing foot creep: results/BALANCE_EXAM_SPEC.md section 6); none = the stock scene.
# --plant = a fitted plant vector of tools/plant_fit_cl.py (B7, the robot-like sim), through the PATCHED COPY of the launchers exactly as
#   tools/replay_run.sh does it; --cap = the Bridge's torque cap fraction there (the robot: 1.0). --ff 0 = the arm gravity feed-forward off.
# --walk = the walk policy in the rig's walk slot: B5 hands over from / to it, and the sim's standing snapshot (every block's start) is
#   taken under it. Default = $ASPIRED/MovementModule/policy/CURRENT_LOCOMOTION read at launch (operator 2026-11-27: "the locomotion
#   policies may change and the balance policies have to change with them").
# Every scene variant is a NEW file next to the stock one, passed to the sim with -s by the launcher copy (tools/r2s_launcher.py):
#   simulate/config.yaml and the stock MJCF are never written. Order: plant -> payload (tools/scene_payload.py) -> contact.
# Code = the worktree with the commander's balance-exam player (ASPIRED, default Aspired_Robot_Project-balexam: NOT the exam's frozen
# Aspired_Robot_Project-homing). Deterministic like Exam #3 (LOCKSTEP_DET, the plan queued at start-up, arm gravity ff on), on a NUMBERED
# instance (default 60: the walk exam uses 1..13, the plant fit 40..59).
# Output: OUT (default logs/balance_exam/<tag>/) = plan.txt, rig.log, stack.log, reach_<block>.json (raw), score_<block>.json / .txt,
#   summary.json (+ wall_s, dropped frames, contact, targets), and pay<NN>/ per payload level; tools/balance_exam_report.py makes the record.
# Never while tools/exam.sh runs (the walk exam takes the machine's rigs).
set -uo pipefail
SIM="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPOS="${REPOS:-$HOME/Projects/robot_projects/repos}"; export ASPIRED="${ASPIRED:-$REPOS/Aspired_Robot_Project-balexam}"
PY="${PY:-$HOME/Projects/robot_projects/venvs/plantfit/bin/python}"
BAL="${1:-}"; [[ -n "$BAL" && "$BAL" != -* ]] || { sed -n '2,16p' "$0"; exit 1; }; shift
BLOCKS="B0 B1 B1w B2 B3 B4 B5 B6"; K=60; TAG=""; WALK=""; START="-3 0 0"; PLANT=""; CAP="1.0"; CONTACT="elliptic"; FF=1
TARGETS=""; PAYLOADS="0.25 0.5 0.75 1.0"; OUT=""; B4START="-10 0 0"
while [[ $# -gt 0 ]]; do case "$1" in --blocks) BLOCKS="$2"; shift 2;; --instance) K="$2"; shift 2;; --tag) TAG="$2"; shift 2;;
  --walk) WALK="$2"; shift 2;; --start) START="$2"; shift 2;; --plant) PLANT="$2"; shift 2;; --cap) CAP="$2"; shift 2;; --contact) CONTACT="$2"; shift 2;;
  --ff) FF="$2"; shift 2;; --targets) TARGETS="$2"; shift 2;; --payloads) PAYLOADS="$2"; shift 2;; --out) OUT="$2"; shift 2;;
  --b4-start) B4START="$2"; shift 2;;
  *) echo "unknown argument $1"; exit 1;; esac; done
[[ "$K" =~ ^[0-9]+$ && "$K" -ge 60 ]] || { echo "FATAL: instance $K (the balance exam runs on 60 and up)"; exit 2; }
[[ "$CONTACT" == "none" ]] && CONTACT=""
WALK_SRC="--walk"
if [[ -z "$WALK" ]]; then WALK="$(tr -d '[:space:]' < "$ASPIRED/MovementModule/policy/CURRENT_LOCOMOTION" 2>/dev/null)"; WALK_SRC="CURRENT_LOCOMOTION"; fi
[[ -n "$WALK" ]] || { echo "FATAL: no walk policy (--walk, or $ASPIRED/MovementModule/policy/CURRENT_LOCOMOTION)"; exit 2; }
if [[ -z "$TARGETS" ]]; then TARGETS="results/balance_exam_targets_v2.json"; [[ -f "$SIM/$TARGETS" ]] || TARGETS="results/balance_exam_targets_v1.json"; fi
[[ -f "$SIM/$TARGETS" ]] || { echo "FATAL: targets $TARGETS missing"; exit 2; }
for p in "$WALK" "$BAL"; do [[ -f "$ASPIRED/MovementModule/policy/$p/policy.onnx" ]] || { echo "FATAL: policy '$p' is not vendored in $ASPIRED/MovementModule/policy"; exit 2; }; done
pgrep -f '[t]ools/exam[.]sh' >/dev/null && { echo "FATAL: tools/exam.sh is running"; exit 2; }
TAG="${TAG:-$BAL}"; OUT="${OUT:-$SIM/logs/balance_exam/$TAG}"; mkdir -p "$OUT"
case "$OUT" in "$SIM"/*) ;; *) echo "FATAL: OUT must be inside $SIM (the container sees mujoco_sim at /unitree_mujoco/mujoco_sim)"; exit 2;; esac
export LOCOSW_INSTANCE="$K"
SFX="_$K"; JL="$SIM/logs/reach$SFX.jsonl"; RD="$SIM/logs/reach$SFX"; L="$SIM/logs/stack_locosw_latest$SFX.log"; FIFO="$SIM/logs/.sim_stdin$SFX"
BVARS="fwd side turn comb b2w fwd_hold side_hold turn_hold comb_hold"

# the plant (once): its scene + rig variables
LAUNCH="run_mujoco_homing.sh"; BASE_ENV=(); ENCW=""; SC0="scene_comx06_armature_hand790_desk.xml"
if [[ -n "$PLANT" ]]; then
  (cd "$SIM" && "$PY" tools/balance_exam_plant.py "$PLANT" "bx$(tr -cd 'A-Za-z0-9' <<< "$TAG")" "$CAP" > "$OUT/plant.env") \
    || { echo "FATAL: the plant variant failed ($OUT/plant.env)"; exit 2; }
  while IFS= read -r l; do case "$l" in ENC=*) ENCW="${l#ENC=}";; LOCOSW_SCENE=*) SC0="${l#LOCOSW_SCENE=}";; *) BASE_ENV+=("$l");; esac; done < "$OUT/plant.env"
  B="$SIM/../simulate_r2s/build/unitree_mujoco"; [[ -x "$B" ]] || { echo "FATAL: $B missing (tools/r2s_sim_build.sh)"; exit 2; }
  BASE_ENV+=(R2S_MJ_BIN="$B"); LAUNCH=".r2s_homing.sh"
  echo ">>> PLANT VARIANT ACTIVE ($PLANT): ${BASE_ENV[*]} scene $SC0 enc ${ENCW:0:40}..."
fi

scene_for() {   # $1 = payload kg or "" -> the scene file name (plant -> payload -> contact)
  local sc="$SC0"
  if [[ -n "$1" ]]; then sc=$(python3 "$SIM/tools/scene_payload.py" "$sc" "$1") || return 1; fi
  if [[ -n "$CONTACT" ]]; then sc=$(python3 "$SIM/tools/scene_contact.py" "$sc" "$CONTACT") || return 1; fi
  echo "$sc"
}

block_lines() {   # the plan lines of one block
  case "$1" in
    B4) echo "bpush $B4START B4";;   # 10 m from the desk: the 32 pushes carry the robot up to 5.5 m (full1 / bx1, 2026-11-27)
    B5) for v in $BVARS; do echo "bho $START $v"; done;;
    *) echo "reach $START $1";;
  esac
}

block_files() {   # the raw record names of one block
  case "$1" in B5) for v in $BVARS; do echo "B5_$v"; done;; *) echo "$1";; esac
}

launch() {   # $1 = output dir, $2 = blocks, $3 = payload kg or "" -> one rig run; returns 0 when every block has its raw record
  local o="$1" blocks="$2" pay="$3" sc env=("${BASE_ENV[@]}") nb dur to got rc=0 t0 link0 n0 b f
  mkdir -p "$o"; rm -f "$o"/reach_*.json "$o"/score_* "$o"/records.jsonl
  sc=$(scene_for "$pay") || { echo "FATAL: the scene variant failed"; return 2; }
  # always the launcher COPY with the scene named (also the stock scene: the stock launcher would rewrite simulate/config.yaml)
  env+=(LOCOSW_SCENE="$sc"); python3 "$SIM/tools/r2s_launcher.py" || return 2; LAUNCH=".r2s_homing.sh"
  { echo "targets /unitree_mujoco/mujoco_sim/$TARGETS"; for b in $blocks; do block_lines "$b"; done; } > "$o/plan.txt"
  nb=$(grep -cv '^targets' "$o/plan.txt")
  # sim time: per block its own length + the switch / reset / gap; the first item starts at sim 40 s
  dur=$("$PY" - "$SIM/$TARGETS" $blocks <<'PYEOF'
import json, sys
T = json.load(open(sys.argv[1]))["tests"]
B1 = {i["name"]: i for i in T["B1"]}
def mv(n): return B1[n]["move_s"] if n in B1 else 3.0
s = 40.0
for b in sys.argv[2:]:
    if b == "B0": s += 60.0 + 12.0
    elif b == "B4": s += 3 + 24 * 7 + 8 * (mv("both:front_far") + mv("both:front_far>rest") + 9.5) + 12.0
    elif b == "B5": s += 4 * (2 + 4 + 1 + 15 + 12.0) + 4 * (2 + 4 + 1 + 1 + 15 + 12.0) + (5 + 1 + 10 + 12.0)
    else: s += sum(i["move_s"] + i["hold_s"] for i in T[b]) + 12.0
print(int(s))
PYEOF
) || return 2
  bash "$SIM/run_mujoco_homing.sh" stop >/dev/null 2>&1; sleep 1
  rm -rf "$RD"; touch "$JL"; n0=$(wc -l < "$JL"); link0="$(readlink "$L" 2>/dev/null)"
  echo ">>> balance exam $TAG$([[ -n "$pay" ]] && echo " payload $pay kg"): $BAL, blocks $blocks ($nb plan items), about $dur s of sim, instance $K, scene $sc, targets $TARGETS, walk $WALK ($WALK_SRC)"
  t0=$(date +%s)
  (cd "$SIM" && LOCKSTEP_DET=1 LOCKSTEP_DET_FF="$FF" HOMING_TEST_RESET=1 HOMING_PLAN_FILE="/unitree_mujoco/mujoco_sim/${o#$SIM/}/plan.txt" \
     HOMING_WALK="$WALK" HOMING_BALANCE="$BAL" LOCOSW_LOCKSTEP=1 HOMING_SEED=1 METRICS=0 env "${env[@]}" bash "$LAUNCH" > "$o/rig.log" 2>&1 &)
  for i in $(seq 1 60); do [[ "$(readlink "$L" 2>/dev/null)" != "$link0" ]] && break; sleep 1; done
  if [[ -n "$ENCW" ]]; then   # the fitted encoder offsets, before the first block
    for i in $(seq 1 60); do [[ -p "$FIFO" ]] && pgrep -x unitree_mujoco >/dev/null && break; sleep 0.5; done
    sleep 2; echo "enc $ENCW" > "$FIFO"; echo ">>> sent to the sim: enc ${ENCW:0:60}..."
  fi
  to=$((180 + dur * 3))                                  # wall seconds: a lock-step rig runs at 0.5 .. 3 x real time
  for i in $(seq 1 $((to * 2))); do
    [[ $(( $(wc -l < "$JL") - n0 )) -ge $nb ]] && break
    grep -q "sim died" "$o/rig.log" 2>/dev/null && { echo "!! the sim died (rig.log)"; break; }
    sleep 0.5
  done
  got=$(( $(wc -l < "$JL") - n0 ))
  [[ $got -ge $nb ]] || { echo "!! $got of $nb block records within $to s"; rc=3; }
  tail -n "$got" "$JL" > "$o/records.jsonl"
  bash "$SIM/run_mujoco_homing.sh" stop >/dev/null 2>&1
  echo "$(( $(date +%s) - t0 ))" > "$o/wall_s"
  cp "$L" "$o/stack.log" 2>/dev/null
  for b in $blocks; do for f in $(block_files "$b"); do
    if [[ -f "$RD/reach_$f.json" && "$RD/reach_$f.json" -nt "$o/plan.txt" ]]; then
      cp "$RD/reach_$f.json" "$o/"
      (cd "$SIM" && "$PY" tools/balance_exam_score.py "$o/reach_$f.json" --targets "$SIM/$TARGETS" --json "$o/score_$f.json" > "$o/score_$f.txt" 2>&1) \
        || { echo "!! scoring $f failed (score_$f.txt)"; rc=4; }
      tail -1 "$o/score_$f.txt" | cut -c1-400
    else echo "!! $f: no raw record ($(grep -a "\"test\": \"$f\"" "$o/records.jsonl" | head -c 200))"; rc=3; fi
  done; done
  "$PY" - "$o" "$BAL" "${CONTACT:-none}" "$TARGETS" "$sc" "$pay" "$(cat "$o/wall_s")" "$WALK" "$PLANT" "$CAP" "$WALK_SRC" $(for b in $blocks; do block_files "$b"; done) <<'PYEOF'
import json, os, sys
o, bal, contact, targets, scene, pay, wall, blocks = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4], sys.argv[5], sys.argv[6], float(sys.argv[7]), sys.argv[12:]
walk, plant, cap, walk_src = sys.argv[8], sys.argv[9] or None, float(sys.argv[10]), sys.argv[11]
st = os.path.join(o, "stack.log")
drop = sum(1 for l in open(st, errors="replace") if "no MovementModule command for policy frame" in l) if os.path.exists(st) else None
S = {"balance": bal, "walk": walk, "walk_source": walk_src, "plant": plant, "cap": cap if plant else None, "contact": contact, "targets": targets, "scene": scene,
     "payload_kg": float(pay) if pay else None, "wall_s": wall, "dropped_frames": drop, "blocks": {}}
for b in blocks:
    f = os.path.join(o, f"score_{b}.json")
    if os.path.exists(f):
        d = json.load(open(f)); S["blocks"][b] = dict(d["summary"], result=d["result"], fell=d["fell"])
json.dump(S, open(os.path.join(o, "summary.json"), "w"), indent=1)
print(f">>> {o}: wall {wall:.0f} s, dropped lock-step frames {drop}")
PYEOF
  return $rc
}

launch_det() {   # launch, and ONCE more when the stack log shows a dropped lock-step frame (a run that lost a frame is not the
  # deterministic record: 2026-11-27 bx2, a missed bring-up frame under the load of a second rig's start changed the standing snapshot)
  local r=0 d
  launch "$@" || r=$?
  d=$(grep -c "no MovementModule command for policy frame" "$1/stack.log" 2>/dev/null); d=${d:-0}
  if [[ "$d" -gt 0 ]]; then
    echo "!! $1: $d dropped lock-step frame(s): one relaunch (the first try's stack log kept as stack_try1.log)"
    cp "$1/stack.log" "$1/stack_try1.log"; sleep 20; r=0; launch "$@" || r=$?
  fi
  return $r
}

MAIN=""; HASB2=0; for b in $BLOCKS; do [[ "$b" == "B2" ]] && HASB2=1 || MAIN="$MAIN $b"; done
rc=0
if [[ -n "${MAIN// /}" ]]; then launch_det "$OUT" "$MAIN" "" || rc=$?; fi
if [[ $HASB2 == 1 ]]; then
  for kg in $PAYLOADS; do
    pgrep -f '[t]ools/exam[.]sh' >/dev/null && { echo "!! tools/exam.sh started: B2 at $kg kg not run"; rc=3; break; }
    launch_det "$OUT/pay$(printf '%03d' "$("$PY" -c "print(int(round($kg * 100)))")")" "B2" "$kg" || rc=$?
  done
fi
echo ">>> $OUT"; exit $rc
