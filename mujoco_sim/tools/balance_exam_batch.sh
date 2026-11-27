#!/usr/bin/env bash
# balance_exam_batch.sh -- the BALANCE EXAM on many policies, N lock-step rigs at a time (2026-11-27; results/BALANCE_EXAM_SPEC.md
# section 8; the interface with the study side = balance_record_contract.md).
#   bash tools/balance_exam_batch.sh --parallel N --tag TAG [--contact elliptic|none] [--blocks "..."] [--walk SLUG (default: CURRENT_LOCOMOTION)] [--targets FILE]
#                                    [--payloads "0.5 1.0"] <balance slug> ...
# Per policy: tools/balance_exam.sh on instance 60 + slot (slots 0 .. N-1, N <= 4), output OUT/<slug>/, then tools/balance_exam_report.py
# -> OUT/record_<slug>.json -- ALWAYS, also when the run failed (then "complete": false, "error": why). OUT = logs/balance_exam/
# <TAG>_<YYYY-mm-dd_HH-MM-SS>/; the last line printed is ">>> RECORDS <absolute OUT>".
# Guards: refuses to start while tools/exam.sh runs (the walk exam takes the machine's rigs; extra load drops lock-step frames) and
# waits before each further launch while it runs (BATCH_EXAM_WAIT_S, default 3 h; then the policy's record says why); refuses when a
# slot's instance already has a container; /dev/shm above 70 % is cleaned (leaked FastRTPS segments) only when no rig and no exam runs,
# else refused. Policies = folders in $ASPIRED/MovementModule/policy/<slug>/ (ASPIRED default = repos/Aspired_Robot_Project-balexam).
set -uo pipefail
SIM="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PY="${PY:-$HOME/Projects/robot_projects/venvs/plantfit/bin/python}"
N=1; TAG=""; CONTACT="elliptic"; BLOCKS=""; WALK=""; TARGETS=""; PAYLOADS=""; POL=()
while [[ $# -gt 0 ]]; do case "$1" in --parallel) N="$2"; shift 2;; --tag) TAG="$2"; shift 2;; --contact) CONTACT="$2"; shift 2;;
  --blocks) BLOCKS="$2"; shift 2;; --walk) WALK="$2"; shift 2;; --targets) TARGETS="$2"; shift 2;; --payloads) PAYLOADS="$2"; shift 2;;
  -h|--help) sed -n '2,13p' "$0"; exit 0;; -*) echo "unknown argument $1"; exit 1;; *) POL+=("$1"); shift;; esac; done
[[ -n "$TAG" && ${#POL[@]} -gt 0 ]] || { sed -n '2,13p' "$0"; exit 1; }
[[ "$N" =~ ^[1-4]$ ]] || { echo "FATAL: --parallel $N (1..4 rigs)"; exit 2; }
exam_running() { pgrep -f '[t]ools/exam[.]sh' >/dev/null; }
exam_running && { echo "FATAL: tools/exam.sh is running"; exit 2; }
for k in $(seq 0 $((N - 1))); do
  docker ps --format '{{.Names}}' | grep -qx "archb_locosw_$((60 + k))" && { echo "FATAL: instance $((60 + k)) already has a rig (archb_locosw_$((60 + k)))"; exit 2; }
done
pgrep -af '[s]im_state_recorder' >/dev/null && echo "WARN: sim_state_recorder processes are running (orphans?): $(pgrep -af '[s]im_state_recorder' | head -3 | tr '\n' ' ')"
shm=$(df --output=pcent /dev/shm | tail -1 | tr -dc '0-9')
if [[ "$shm" -gt 70 ]]; then
  if docker ps --format '{{.Names}}' | grep -q '^archb_locosw'; then echo "FATAL: /dev/shm at $shm % and rigs are running: clean it when they are done"; exit 2; fi
  echo ">>> /dev/shm at $shm %: cleaning the leaked FastRTPS segments (no rig, no exam running)"
  docker run --rm --ipc=host --entrypoint bash ros2-humble-dev:latest -c 'source /opt/ros/humble/setup.bash; fastdds shm clean' >/dev/null 2>&1
  echo ">>> /dev/shm now $(df --output=pcent /dev/shm | tail -1 | tr -d ' ')"
fi
STAMP="$(date +%Y-%m-%d_%H-%M-%S)"; OUT="$SIM/logs/balance_exam/${TAG}_$STAMP"; mkdir -p "$OUT"
# no --walk = each policy's run reads CURRENT_LOCOMOTION at its launch
EX=(--contact "$CONTACT"); [[ -n "$WALK" ]] && EX+=(--walk "$WALK"); [[ -n "$BLOCKS" ]] && EX+=(--blocks "$BLOCKS"); [[ -n "$TARGETS" ]] && EX+=(--targets "$TARGETS")
[[ -n "$PAYLOADS" ]] && EX+=(--payloads "$PAYLOADS")
echo ">>> balance exam batch $TAG ($STAMP): ${#POL[@]} policies, $N rigs (instances 60..$((59 + N))), ${EX[*]}, walk ${WALK:-CURRENT_LOCOMOTION = $(cat "${ASPIRED:-$HOME/Projects/robot_projects/repos/Aspired_Robot_Project-balexam}/MovementModule/policy/CURRENT_LOCOMOTION" 2>/dev/null)} -> $OUT"
declare -A SLOT_PID
t_batch=$(date +%s)

record() {   # $1 = policy, $2 = the run's exit code (or why it did not run): the policy's record, ALWAYS
  local p="$1" rc="$2" err=()
  [[ "$rc" == "0" ]] || err=(--error "balance_exam.sh exit $rc ($(grep -a -E 'FATAL|!!' "$OUT/$p.log" 2>/dev/null | head -3 | tr '\n' ' ' | cut -c1-300))")
  "$PY" "$SIM/tools/balance_exam_report.py" "$OUT/$p" --out "$OUT/record_$p.json" --tag "$TAG" --stamp "$STAMP" ${WALK:+--walk "$WALK"} "${err[@]}" 2>&1 | head -3 \
    || echo "!! $p: the report failed"
  if [[ ! -f "$OUT/record_$p.json" ]]; then   # the report itself failed: the contract's minimal record
    "$PY" - "$OUT/record_$p.json" "$p" "$TAG" "$STAMP" "$WALK" "report failed after balance_exam.sh exit $rc" <<'PYEOF'
import json, sys
o, p, tag, stamp, walk, why = sys.argv[1:7]
json.dump({"kind": "balance_exam", "version": 1, "complete": False, "error": why, "balance": p,
           "meta": {"tag": tag, "stamp": stamp, "walk": walk}, "score": None, "constraints": None, "feasible": False, "metrics": {}, "blocks": {}},
          open(o, "w"), indent=1)
PYEOF
  fi
}

run_one() {   # $1 = policy, $2 = instance: the exam, then its record, in ONE background job (no race between the two)
  local p="$1" K="$2" rc
  bash "$SIM/tools/balance_exam.sh" "$p" --instance "$K" --tag "${TAG}_$p" --out "$OUT/$p" "${EX[@]}" > "$OUT/$p.log" 2>&1; rc=$?
  echo "$rc" > "$OUT/$p.rc"
  record "$p" "$rc"
}

for p in "${POL[@]}"; do
  while :; do   # a free slot
    free=""
    for k in $(seq 0 $((N - 1))); do
      if [[ -n "${SLOT_PID[$k]:-}" ]] && ! kill -0 "${SLOT_PID[$k]}" 2>/dev/null; then wait "${SLOT_PID[$k]}" 2>/dev/null; unset "SLOT_PID[$k]"; fi
      [[ -z "${SLOT_PID[$k]:-}" && -z "$free" ]] && free="$k"
    done
    [[ -n "$free" ]] && break
    sleep 5
  done
  waited=0
  while exam_running; do   # never launch a rig while the walk exam runs
    [[ $waited -eq 0 ]] && echo ">>> $(date +%H:%M) tools/exam.sh is running: $p waits"
    sleep 30; waited=$((waited + 30))
    [[ $waited -ge ${BATCH_EXAM_WAIT_S:-10800} ]] && break
  done
  if exam_running; then
    echo "!! $p: not run (tools/exam.sh still running after ${BATCH_EXAM_WAIT_S:-10800} s)"; echo "exam.sh" > "$OUT/$p.rc"
    record "$p" "not run: tools/exam.sh still running after ${BATCH_EXAM_WAIT_S:-10800} s"; continue
  fi
  K=$((60 + free))
  echo ">>> $(date +%H:%M:%S) $p on instance $K"
  run_one "$p" "$K" &
  SLOT_PID[$free]=$!
  sleep 15   # staggered starts: the rigs' bring-ups do not overlap
done
wait   # every job: its exam and its record
echo ">>> batch $TAG done in $(( $(date +%s) - t_batch )) s"
for p in "${POL[@]}"; do
  "$PY" -c "import json,sys; r=json.load(open(sys.argv[1])); s=r.get('score') or {}; print(f\"   {r['balance']:28s} complete {r['complete']!s:5s} lin {s.get('total_lin', 0):6.1f} log {s.get('total_log', 0):6.1f} feasible {r['feasible']} {r.get('constraints')} {r.get('error') or ''}\")" "$OUT/record_$p.json" 2>/dev/null \
    || echo "   $p: no record"
done
echo ">>> RECORDS $OUT"
