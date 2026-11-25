#!/usr/bin/env bash
# replay_motor_runs.sh <variant> [<variant> ...] -- the closed-loop replay queue of the MOTOR-MODEL check (real2sim, 2026-11-25;
# results/REPLAY_MOTOR_2026-11-25.md): every robot run under each plant variant through tools/replay_run.sh (tag mot_<run>_<variant>),
# at most 8 rigs at once on instances 40..47, >= 20 s between launches. Before EVERY launch: no tools/exam.sh may be running and the
# clock must be before CUTOFF (the study's exams take this PC's rigs 1..13 when the VM's trials land); otherwise it stops launching.
# A tag whose dir already holds record.json + rows.csv is skipped (re-runnable). Variants = the VAR table below:
#   name -> "<delay frames>|<plant_variant.py args, or - for the rig's model>|<tau cap fraction, or ->|<27 encoder offsets or zero>[|<gear loss h,k,a or ->[|<flex i:k,..>]]"
set -uo pipefail
SIM="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUTD="$SIM/logs/replay/motor"; mkdir -p "$OUTD"; LOG="$OUTD/driver.log"; CUTOFF="${CUTOFF:-08:15}"
FR="--fric hips=6,knee=3,ankles=1.5"; VIS="--damp left_hip_roll=3.9,right_hip_roll=7.5,left_hip_pitch=2.7,right_hip_pitch=1.6"
declare -A VAR=(
  [d6]="6|-|-|zero" [fr]="2|$FR|-|zero" [frd6]="6|$FR|-|zero"
  [d4]="4|-|-|zero" [d8]="8|-|-|zero" [vis]="2|$VIS|-|zero" [frd6vis]="6|$FR $VIS|-|zero"
  [fr10d6]="6|--fric hips=10,knee=6,ankles=2|-|zero" [hr8d6]="6|--fric hip_roll=8|-|zero" [nocap]="2|-|10|zero"
)
[[ -f "$OUTD/extra_variants.sh" ]] && source "$OUTD/extra_variants.sh"   # later stages add VAR[...] entries here (kept with the results)
RUNS=("1124_uni|2026-11-24_114159_balance_lm7t_enc02_uni|" "1124_cover|2026-11-24_160401_balance_lm7t_enc02_cover|"
      "1124_surg1|2026-11-24_161335_balance_lm7t_t58w_surg|" "1124_surg2|2026-11-24_161813_balance_lm7t_t58w_surg|"
      "1123_enc02|2026-11-23_091854_balance_lm7s_enc02|" "1123_t58|2026-11-23_092509_balance_s5_t58|s5_stillness_t58"
      "1123_t94|2026-11-23_105404_balance_s5_t94|s5_stillness_t94" "1120_t28w|2026-11-20_165257_balance_lm7r_encup_t28w|")
SLOTS=(40 41 42 43 44 45 46 47); declare -A PID=(); LAST=0; GAP=20
log() { echo "$(date +%H:%M:%S) $*" | tee -a "$LOG"; }
free_slot() { for k in "${SLOTS[@]}"; do p="${PID[$k]:-}"; if [[ -z "$p" ]] || ! kill -0 "$p" 2>/dev/null; then echo "$k"; return 0; fi; done; return 1; }
for V in "$@"; do
  [[ -n "${VAR[$V]:-}" ]] || { log "unknown variant $V"; continue; }
  IFS='|' read -r DELAY PV CAP ENC GEAR FLEX <<< "${VAR[$V]}"
  SCENE=""
  if [[ "$PV" != "-" ]]; then SCENE="$(python3 "$SIM/tools/plant_variant.py" "$V" $PV 2>>"$LOG" | head -1)" || { log "plant_variant failed for $V"; continue; }; fi
  for r in "${RUNS[@]}"; do
    IFS='|' read -r RUN STAMP WALK <<< "$r"
    TAG="mot_${RUN}_${V}"; D="$SIM/logs/replay/$TAG"
    if [[ -f "$D/record.json" && -f "$D/rows.csv" ]]; then log "skip $TAG (done)"; continue; fi
    while true; do
      if [[ "$(date +%H:%M)" > "$CUTOFF" || "$(date +%H:%M)" == "$CUTOFF" ]]; then log "STOP: $CUTOFF reached, no new launch"; break 3; fi
      if pgrep -f "[t]ools/exam[.]sh" >/dev/null; then log "STOP: an exam is running (tools/exam.sh), no new launch"; break 3; fi
      K="$(free_slot)" && (( $(date +%s) - LAST >= GAP )) && break
      sleep 2
    done
    ARGS=(--enc "$ENC" --instance "$K" --tag "$TAG" --delay "$DELAY" --record)
    [[ -n "$SCENE" ]] && ARGS+=(--scene "$SCENE"); [[ "$CAP" != "-" ]] && ARGS+=(--cap "$CAP"); [[ -n "$WALK" ]] && ARGS+=(--walk "$WALK"); [[ -n "${GEAR:-}" && "$GEAR" != "-" ]] && ARGS+=(--gear "$GEAR"); [[ -n "${FLEX:-}" ]] && ARGS+=(--flex "$FLEX")
    bash "$SIM/tools/replay_run.sh" "$HOME/robot_recordings/tabs_$STAMP/replay_plan.json" "${ARGS[@]}" > "$OUTD/launch_$TAG.log" 2>&1 &
    PID[$K]=$!; LAST=$(date +%s)
    log "launch $TAG on instance $K (pid ${PID[$K]}): ${ARGS[*]:4}"
  done
done
for k in "${SLOTS[@]}"; do p="${PID[$k]:-}"; [[ -n "$p" ]] && wait "$p"; done
log "queue $*: all launched rigs finished"
