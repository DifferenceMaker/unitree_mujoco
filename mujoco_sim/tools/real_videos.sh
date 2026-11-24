#!/usr/bin/env bash
# real_videos.sh [run ...] -- the real2sim videos with the REAL robot (bag playback) next to its sim replay (tools/replay_video.py),
# 2026-11-24. Per run: the full run at 2x and the 30 s cut (1x) where the robot and the sim differ most while walking, into
# logs/replay/video/real_<run>_{full_2x,cut_1x}.mp4 (+ render_real_<run>_*.log).
#   bash tools/real_videos.sh                       both runs (lm7s_enc02, lm7r_encup_t28w)
#   bash tools/real_videos.sh lm7s_enc02
#   EXTRA='sim, pre-bag fit=logs/replay/prebag_%s_fit' bash tools/real_videos.sh      a third panel; %s = the run (e.g. lm7s_enc02)
set -euo pipefail
cd "$(dirname "$0")/.."
PY=${PY:-$HOME/miniconda3/envs/tv/bin/python}
declare -A BAG=([lm7s_enc02]=bag_2026-11-23_091854_balance_lm7s_enc02 [lm7r_encup_t28w]=bag_2026-11-20_165257_balance_lm7r_encup_t28w)
RUNS=("$@"); [ ${#RUNS[@]} -eq 0 ] && RUNS=(lm7s_enc02 lm7r_encup_t28w)
OUT=logs/replay/video
mkdir -p "$OUT"
for run in "${RUNS[@]}"; do
  bag=${BAG[$run]:?unknown run $run}
  panels=("robot (real, playback)=bag:$HOME/robot_bags/$bag" "sim, ankle gap P6=logs/replay/vid_${run}_P6")
  [ -n "${EXTRA:-}" ] && panels+=("$(printf "$EXTRA" "$run")")
  MUJOCO_GL=egl "$PY" tools/replay_video.py "${panels[@]}" --speed 2 --out "$OUT/real_${run}_full_2x.mp4" 2>&1 | tee "$OUT/render_real_${run}_full.log"
  MUJOCO_GL=egl "$PY" tools/replay_video.py "${panels[@]}" --auto-window 30 --speed 1 --out "$OUT/real_${run}_cut_1x.mp4" 2>&1 | tee "$OUT/render_real_${run}_cut.log"
done
