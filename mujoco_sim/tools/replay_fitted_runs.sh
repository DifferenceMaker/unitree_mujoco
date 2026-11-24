#!/usr/bin/env bash
# replay_fitted_runs.sh [main|extra|post|all] -- the closed-loop replay queue of tools/replay_fitted.py (real2sim, 2026-11-24): every robot run
# x every offset variant through tools/replay_run.sh (tag fit_<run>_<variant>), at most 4 rigs at once on instances 40..43, >= 30 s
# between launches. Before EVERY launch: no tools/exam.sh may be running and the clock must be before 22:00 (the study's exams start on
# this PC at ~22:40 on instances 1..13); otherwise the queue stops launching and waits for the rigs already running.
# A tag whose dir already holds record.json + rows.csv is skipped (re-runnable). 1124_cover runs with --record (the video's sim panels).
set -uo pipefail
SIM="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SET="${1:-main}"; OUTD="$SIM/logs/replay/fitted"; mkdir -p "$OUTD"; LOG="$OUTD/driver.log"
VJ="$OUTD/variants.json"; [[ -f "$VJ" ]] || { echo "run: python3 tools/replay_fitted.py vectors"; exit 1; }
SLOTS=(40 41 42 43); declare -A PID=(); LAST=0; GAP=30; CUTOFF="22:00"
log() { echo "$(date +%H:%M:%S) $*" | tee -a "$LOG"; }
mapfile -t JOBS < <(python3 - "$VJ" "$SET" <<'PY'
import json, sys
V = json.load(open(sys.argv[1])); s = sys.argv[2]
names = V[s] if s in ("main", "extra", "post") else V["main"] + V["extra"]
for run, stamp, walk in V["runs"]:
    for n in names:
        print("|".join([run, n, f"/home/aspired-comp-2/robot_recordings/tabs_{stamp}/replay_plan.json", walk or "-", V["wire"][n]]))   # "|": a tab is IFS whitespace (an empty field would collapse)
PY
)
log "queue $SET: ${#JOBS[@]} jobs"
free_slot() { for k in "${SLOTS[@]}"; do p="${PID[$k]:-}"; if [[ -z "$p" ]] || ! kill -0 "$p" 2>/dev/null; then echo "$k"; return 0; fi; done; return 1; }
for job in "${JOBS[@]}"; do
  IFS='|' read -r RUN VAR PLAN WALK ENC <<< "$job"; [[ "$WALK" == "-" ]] && WALK=""
  TAG="fit_${RUN}_${VAR}"; D="$SIM/logs/replay/$TAG"
  if [[ -f "$D/record.json" && -f "$D/rows.csv" ]]; then log "skip $TAG (done)"; continue; fi
  while true; do
    if [[ "$(date +%H:%M)" > "$CUTOFF" || "$(date +%H:%M)" == "$CUTOFF" ]]; then log "STOP: $CUTOFF reached, no new launch"; break 2; fi
    if pgrep -f "[t]ools/exam[.]sh" >/dev/null; then log "STOP: an exam is running (tools/exam.sh), no new launch"; break 2; fi
    K="$(free_slot)" && (( $(date +%s) - LAST >= GAP )) && break
    sleep 2
  done
  EXTRA=(); [[ -n "$WALK" ]] && EXTRA+=(--walk "$WALK"); [[ "$RUN" == "1124_cover" ]] && EXTRA+=(--record)
  bash "$SIM/tools/replay_run.sh" "$PLAN" --enc "$ENC" --instance "$K" --tag "$TAG" "${EXTRA[@]}" > "$OUTD/launch_$TAG.log" 2>&1 &
  PID[$K]=$!; LAST=$(date +%s)
  log "launch $TAG on instance $K (pid ${PID[$K]}) ${EXTRA[*]}"
done
for k in "${SLOTS[@]}"; do p="${PID[$k]:-}"; [[ -n "$p" ]] && wait "$p"; done
log "queue $SET: all launched rigs finished"
