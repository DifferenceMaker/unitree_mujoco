#!/usr/bin/env bash
# ol_videos.sh -- the 3-panel real2sim video of the 2026-11-24 robot run (lm7t_enc02_uni): the robot (bag playback) | the closed-loop
# sim (same velocity commands, ankle gap P6) | the OPEN-LOOP sim (the robot's joints, floor contact only, re-synced every 2 s;
# tools/replay_openloop.py). Full run at 2x, two 1x cuts (the right-vy block 71.5-73.9 s with the left blocks before it; the right
# rotation in place 119.9-127.3 s with the left one before it) and the static figure, into logs/replay/video/ol_*.
# Prerequisites (once): replay_run.sh <plan> --enc P6 --record --instance 40 --tag vid_lm7t_enc02_uni_P6
#                       replay_openloop.py <bag>  (-> logs/replay/openloop/lm7t_enc02_uni_joints_w2)
set -euo pipefail
cd "$(dirname "$0")/.."
PY=${PY:-$HOME/miniconda3/envs/tv/bin/python}
RUN=lm7t_enc02_uni
BAG=$HOME/robot_bags/bag_2026-11-24_114159_balance_lm7t_enc02_uni
OL=${OL:-logs/replay/openloop/${RUN}_joints_w2}
OUT=logs/replay/video
P=("robot (real, playback)=bag:$BAG"
   "sim, closed loop (same velocity commands, ankle gap P6)=logs/replay/vid_${RUN}_P6"
   "sim, open loop (robot's joints, floor contact only, re-synced every 2 s)=ol:$OL")
mkdir -p "$OUT"
r() { MUJOCO_GL=egl "$PY" tools/replay_video.py "${P[@]}" "$@" 2>&1; }
r --speed 2 --out "$OUT/ol_${RUN}_full_2x.mp4" | tee "$OUT/render_ol_${RUN}_full.log"
r --t0 58 --t1 88 --out "$OUT/ol_${RUN}_cut_right_vy_1x.mp4" | tee "$OUT/render_ol_${RUN}_right_vy.log"
r --t0 100 --t1 130 --out "$OUT/ol_${RUN}_cut_right_turn_1x.mp4" | tee "$OUT/render_ol_${RUN}_right_turn.log"
"$PY" tools/replay_figure.py "sim, closed loop P6=logs/replay/vid_${RUN}_P6" --bag "$BAG" --ol "$OL" --out "$OUT/ol_${RUN}_lean.png" \
  --title "$RUN (2026-11-24): the robot (bag) vs the closed-loop sim (P6) and the open-loop sim (robot's joints, re-synced every 2 s)"
