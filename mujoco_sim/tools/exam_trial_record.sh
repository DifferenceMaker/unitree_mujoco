#!/usr/bin/env bash
# exam_trial_record.sh -- re-run the Exam #3 rev 3 HOMING trials of one walk policy on ONE lock-step rig, WITH the full state recorded,
# for a video of what the robot does in a given trial (2026-11-26; render: tools/exam_trial_render.py).
#   bash mujoco_sim/tools/exam_trial_record.sh --walk s6_t37 --trials "3 6" [--instance 60] [--plan exam|homing] [--balance SLUG]
#        [--seed 1] [--n 10] [--stop-dist 0.25] [--out DIR] [--compare RECORD.json] [--cpus LIST] [--timeout-min 90]
# The rig = one tools/exam.sh worker of `exam.sh --exam 3 --rev 3` (frozen; this script copies its launch, never calls it): the desk
# scene, the exam #2 commander knobs (turn law p, HOMING_DESK, 120 s timeout, T0 15 s), the de-randomized DETENV (LOCKSTEP_DET=1,
# LOCKSTEP_DET_FF=1 = the arm gravity ff started by the stack, HOMING_PLAN_FILE, HOMING_TEST_RESET=1, HOMING_ENC_STRESS_STANDS=3,
# HOMING_LADDER_TOPS of tools/exam_score.py), HOMING_SEED, stop 0.25 m. The whole plan is queued in the commander at start-up; this
# script only waits for the homing records, then stops the rig after the LAST requested trial's record.
# --plan exam (default) = the exam's own plan file: handover x3, ladders, pushes, the N homing trials, enc -- the same item indices as
#   the exam, so the commander's per-item localiser-noise reseed (n_item) and therefore every trial match the stored record
#   bit for bit. Costs the pre-homing tests (~970 s of sim, a few wall minutes).
# --plan homing = the N trial lines only (faster; trial k is plan item k instead of item k + 5, so the pose noise between the teleport
#   and the goto differs and the trials need not match the exam's).
# Recorded (OUT, default mujoco_sim/logs/exam_video/<stamp>_<walk>/): state.bin/.json (tools/sim_state_recorder.py: base pose + 27
# joints at 50 Hz of sim time = the replay), aux_cmd.* + aux_aux.* (tools/exam_trial_aux_recorder.py: the motor targets of
# rt/lockstep/cmd at 100 Hz, foot forces / positions, base velocity at 50 Hz), trials.jsonl (this run's homing records),
# traj/<traj_file>.csv (the commander's 10 Hz trajectory per trial), teleports.txt, plan.txt, rig.log, stack.log, mujoco.log, ff.log,
# meta.json, compare.txt (with --compare: result / t_total per trial vs a stored exam record).
# Rules: one numbered instance only (LOCOSW_INSTANCE exported before every launcher call, stop included); waits while a tools/exam.sh
# runs; refuses an instance whose container already exists.
set -uo pipefail
SIM="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPOS="${REPOS:-$HOME/Projects/robot_projects/repos}"
ASPIRED_W="${ASPIRED:-$REPOS/Aspired_Robot_Project-homing}"; MMP="$ASPIRED_W/MovementModule/policy"
TV_PY="${TV_PY:-$HOME/miniconda3/envs/tv/bin/python}"
WALK=""; TRIALS=""; K=60; PLAN=exam; BAL=""; SEED=1; N=10; STOP_DIST=0.25; OUT=""; COMPARE=""; CPUS=""; TMO_MIN=90
while [[ $# -gt 0 ]]; do case "$1" in
  --walk) WALK="$2"; shift 2;; --trials) TRIALS="$2"; shift 2;; --instance) K="$2"; shift 2;; --plan) PLAN="$2"; shift 2;;
  --balance) BAL="$2"; shift 2;; --seed) SEED="$2"; shift 2;; --n) N="$2"; shift 2;; --stop-dist) STOP_DIST="$2"; shift 2;;
  --out) OUT="$2"; shift 2;; --compare) COMPARE="$(readlink -f "$2")"; shift 2;; --cpus) CPUS="$2"; shift 2;; --timeout-min) TMO_MIN="$2"; shift 2;;
  -h|--help) sed -n '2,26p' "$0"; exit 0;; *) echo "unknown arg: $1"; exit 1;; esac; done
[[ -n "$WALK" && -n "$TRIALS" ]] || { sed -n '2,26p' "$0"; exit 1; }
[[ "$K" =~ ^[0-9]+$ && "$K" -ge 1 ]] || { echo "FATAL: --instance must be a number >= 1 (an un-numbered launch or stop touches other rigs)"; exit 1; }
[[ "$PLAN" == exam || "$PLAN" == homing ]] || { echo "FATAL: --plan exam|homing"; exit 1; }
TMAX=0; for t in $TRIALS; do [[ "$t" =~ ^[0-9]+$ && "$t" -ge 1 && "$t" -le "$N" ]] || { echo "FATAL: trial '$t' not in 1..$N"; exit 1; }; [[ $t -gt $TMAX ]] && TMAX=$t; done
export LOCOSW_INSTANCE="$K"
[[ -n "$CPUS" ]] && export LOCOSW_CPUS="$CPUS"
if [[ -z "$BAL" ]]; then BAL="$(tr -d '[:space:]' < "$MMP/CURRENT_BALANCE" 2>/dev/null)"; fi
[[ -f "$MMP/$BAL/policy.onnx" ]] || { echo "FATAL: balance policy '$BAL' not vendored in $MMP"; exit 1; }
[[ -f "$MMP/$WALK/policy.onnx" ]] || echo ">>> walk '$WALK' is not vendored in $MMP: the launcher stages it from the milestones (the records then carry that name)"

# never beside a running exam (the operator's rule), never on an instance that is already up
while ps -eo args | grep -v grep | grep -q "tools/exam\.sh"; do echo ">>> $(date +%T) a tools/exam.sh is running -- waiting"; sleep 30; done
if docker ps -a --format '{{.Names}}' | grep -qx "archb_locosw_$K"; then echo "FATAL: container archb_locosw_$K exists (instance $K in use)"; exit 1; fi

STAMP="$(date +%Y-%m-%d_%H-%M-%S)"
OUT="${OUT:-$SIM/logs/exam_video/${STAMP}_$WALK}"; mkdir -p "$OUT/traj"; OUT="$(cd "$OUT" && pwd)"
case "$OUT/" in "$SIM/logs/"*) ;; *) echo "FATAL: --out must be under $SIM/logs (the container reads the plan file there)"; exit 1;; esac
PLAN_CTR="/unitree_mujoco/mujoco_sim/${OUT#$SIM/}/plan.txt"
LTOPS="$(cd "$SIM/tools" && python3 -c 'import exam_score as e; print(e.ladder_tops_env(3))')" || { echo "FATAL: no rev-3 ladder tops"; exit 1; }
{
  if [[ "$PLAN" == exam ]]; then for p in default right_up_left_side both_forward; do echo "handover -3 0 0 $p"; done; echo "ladders -3 0 180"; echo "pushes -3 0 180"; fi
  python3 "$SIM/tools/homing_starts.py" --goal "0.35 0 0" --n "$N" | sed 's/^/trial /; s/$/ 0.35 0 0/'
  [[ "$PLAN" == exam ]] && echo "enc"
} > "$OUT/plan.txt"
# the exam #2 commander knobs + the Exam #3 rev 3 DETENV (tools/exam.sh)
export HOMING_TURN_LAW=p HOMING_DESK="0.8 1.2" HOMING_TIMEOUT_S=120 HOMING_TRIAL_T0=15
DETENV=(LOCKSTEP_DET=1 LOCKSTEP_DET_FF=1 HOMING_PLAN_FILE="$PLAN_CTR" HOMING_TEST_RESET=1 HOMING_ENC_STRESS_STANDS=3 HOMING_LADDER_TOPS="$LTOPS")
JL="$SIM/logs/homing_trials_$K.jsonl"
for f in handover staircase pushes homing_trials stumble enc; do touch "$SIM/logs/${f}_$K.jsonl"; done
B_HM=$(wc -l < "$JL")
printf '{"walk": "%s", "balance": "%s", "trials": "%s", "instance": %s, "plan": "%s", "seed": %s, "n": %s, "stop_dist": %s, "ladder_tops": "%s", "homing_base": %s, "stamp": "%s", "aspired": "%s", "aspired_head": "%s", "sim_build": "%s"}\n' \
  "$WALK" "$BAL" "$TRIALS" "$K" "$PLAN" "$SEED" "$N" "$STOP_DIST" "$LTOPS" "$B_HM" "$STAMP" "$ASPIRED_W" "$(git -C "$ASPIRED_W" log -1 --format=%h 2>/dev/null)" \
  "$(date -r "$SIM/../simulate/build/unitree_mujoco" '+%Y-%m-%d %H:%M')" > "$OUT/meta.json"
echo "##### $(date +%T) exam trial record: walk $WALK, balance $BAL, trials [$TRIALS] (run to trial $TMAX), plan $PLAN ($(wc -l < "$OUT/plan.txt") items), seed $SEED, instance $K -> $OUT"

REC_PID=""; AUX_PID=""; STOPPED=0
finish() {   # recorders, then this instance's rig (LOCOSW_INSTANCE=$K is exported: the launcher's stop touches nothing else)
  [[ $STOPPED -eq 1 ]] && return; STOPPED=1
  [[ -n "$REC_PID" ]] && { kill -INT "$REC_PID" 2>/dev/null; wait "$REC_PID" 2>/dev/null; }
  [[ -n "$AUX_PID" ]] && { kill -INT "$AUX_PID" 2>/dev/null; wait "$AUX_PID" 2>/dev/null; }
  LOCOSW_INSTANCE="$K" bash "$SIM/run_mujoco_homing.sh" stop >/dev/null 2>&1
}
trap 'finish; exit 130' INT TERM

link0="$(readlink "$SIM/logs/stack_locosw_latest_$K.log" 2>/dev/null)"
"$TV_PY" "$SIM/tools/sim_state_recorder.py" --domain $((1 + K)) --out "$OUT/state" > "$OUT/rec_state.log" 2>&1 &
REC_PID=$!
"$TV_PY" "$SIM/tools/exam_trial_aux_recorder.py" --domain $((1 + K)) --out "$OUT/aux" > "$OUT/rec_aux.log" 2>&1 &
AUX_PID=$!
(cd "$SIM" && env "${DETENV[@]}" LOCOSW_INSTANCE="$K" HOMING_WALK="$WALK" HOMING_BALANCE="$BAL" HOMING_STOP_DIST="$STOP_DIST" LOCOSW_LOCKSTEP=1 \
   HOMING_SEED="$SEED" METRICS=0 bash run_mujoco_homing.sh > "$OUT/rig.log" 2>&1 &)
for i in $(seq 1 60); do [[ "$(readlink "$SIM/logs/stack_locosw_latest_$K.log" 2>/dev/null)" != "$link0" ]] && break; sleep 1; done
L="$SIM/logs/stack_locosw_latest_$K.log"; ok=0
grep -o 'robot_scene -> [^ ]*' "$OUT/rig.log" 2>/dev/null | head -1 | sed "s/^/[$K] scene= /"
for i in $(seq 1 400); do
  grep -q "\[homing\] pose=" "$L" 2>/dev/null && { ok=1; break; }
  grep -q "Traceback\|refused\|sim died" "$L" 2>/dev/null && [[ $i -gt 30 ]] && break; sleep 1; done
if [[ $ok -ne 1 ]]; then
  echo "[$K] !! rig / commander did not come up"; grep -aE 'Traceback|refused|sim died|ENGAGED' "$L" | tail -3; finish; exit 2
fi
grep -a "LOCK-STEP DET: plan" "$L" | head -1 | sed "s/^/[$K] /"
balx="$(grep -a -m1 -o 'SHADOW POLICY[^:]*: [^:]*' "$L" | sed 's/.*: //')"
[[ "$balx" == "$BAL" ]] && echo "[$K] balance in the rig: $balx" || echo "[$K] !! balance in the rig '$balx' != $BAL"
for i in $(seq 1 30); do docker exec "archb_locosw_$K" grep -q "tau_ff first sample" /tmp/arm_ff_only.log 2>/dev/null && break; sleep 1; done
if docker exec "archb_locosw_$K" grep -q "tau_ff first sample" /tmp/arm_ff_only.log 2>/dev/null; then
  echo "[$K] $(date +%T) arm ff ON -- $(docker exec "archb_locosw_$K" grep -o "first sample.*" /tmp/arm_ff_only.log | cut -c1-100)"
else echo "[$K] !! arm ff: no first sample after 30 s (the exam would flag NO_ARM_FF)"; fi

deadline=$(( $(date +%s) + TMO_MIN * 60 )); last=-1
while [[ $(date +%s) -lt $deadline ]]; do
  n=$(( $(wc -l < "$JL") - B_HM ))
  if [[ $n -ne $last ]]; then
    last=$n; M=$(ls -t "$SIM"/logs/mujoco_locosw_*_"$K".log 2>/dev/null | head -1)
    echo "[$K] $(date +%T) homing records $n / $TMAX | $(grep -aE 'HEADLESS\] sim_t' "$M" 2>/dev/null | tail -1 | cut -c1-90)"
  fi
  [[ $n -ge $TMAX ]] && break
  docker ps --format '{{.Names}}' | grep -qx "archb_locosw_$K" || { echo "[$K] !! container gone"; break; }
  sleep 5
done
sleep 3   # the recorders get the last frames of the settle
tail -n +"$((B_HM + 1))" "$JL" > "$OUT/trials.jsonl"
docker exec "archb_locosw_$K" cat /tmp/arm_ff_only.log > "$OUT/ff.log" 2>/dev/null
finish
cp "$(readlink -f "$L")" "$OUT/stack.log" 2>/dev/null
M=$(ls -t "$SIM"/logs/mujoco_locosw_*_"$K".log 2>/dev/null | head -1); [[ -n "$M" ]] && cp "$M" "$OUT/mujoco.log"
grep -a "\[homing\] trial: teleport to" "$OUT/stack.log" > "$OUT/teleports.txt"
python3 - "$OUT/trials.jsonl" "$SIM/logs/homing_traj_$K" "$OUT/traj" <<'PY'
import json, shutil, sys, os
for l in open(sys.argv[1]):
    if l.strip():
        f = json.loads(l).get("traj_file")
        if f and os.path.exists(os.path.join(sys.argv[2], f)): shutil.copy(os.path.join(sys.argv[2], f), sys.argv[3])
PY
echo "[$K] $(date +%T) $(grep -c . "$OUT/trials.jsonl") records ($(grep -c '"ARRIVED"' "$OUT/trials.jsonl") ARRIVED) | $(tail -1 "$OUT/rec_state.log") | $(tail -1 "$OUT/rec_aux.log")"
if [[ -n "$COMPARE" ]]; then
  python3 - "$COMPARE" "$OUT/trials.jsonl" <<'PY' | tee "$OUT/compare.txt"
import json, sys
st = json.load(open(sys.argv[1])).get("homing") or []
me = [json.loads(l) for l in open(sys.argv[2]) if l.strip()]
print(f"{'trial':>5} | {'stored result':>14} {'t_total':>8} {'t_start':>9} | {'this run':>14} {'t_total':>8} {'t_start':>9} | match")
for r in me:
    s = next((x for x in st if x.get("trial") == r.get("trial")), None)
    if s is None: print(f"{r.get('trial'):>5} | (not in the stored record)"); continue
    same = s.get("result") == r.get("result") and s.get("t_total") == r.get("t_total") and s.get("final_pose") == r.get("final_pose")
    print(f"{r['trial']:>5} | {s.get('result'):>14} {s.get('t_total'):>8} {s.get('t_start'):>9} | {r.get('result'):>14} {r.get('t_total'):>8} {r.get('t_start'):>9} | "
          f"{'EXACT' if same else 'differs'} (final pose stored {s.get('final_pose')} this {r.get('final_pose')})")
PY
fi
echo "##### $(date +%T) done -> $OUT"
