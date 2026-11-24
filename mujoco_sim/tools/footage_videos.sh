#!/usr/bin/env bash
# footage_videos.sh -- the 2026-11-24 robot run (lm7t_enc02_uni) as CAMERA FOOTAGE | the robot's recorded joints played back in the sim |
# the closed-loop sim under the same commands with our encoder guess (P6), 1x, from a camera FIXED like the real one
# (tools/replay_video.py: video: panel + --fixed-cam). Two clips, the operator's cuts of his recording in ~/Videos:
#   sideways (left 0.25 / 0.30, right 0.30 m/s)   lm7t_enc02_uni_vy.mp4, its first frame = replay t 57.93 s
#   turn in place (left, then right, 0.6 rad/s)   lm7t_enc02_uni_wz.mp4, its first frame = replay t 99.80 s
# Time offsets: the cross-correlation of the footage's frame-difference energy around the robot with the bag's leg-joint speed
# (peaks 0.65, both within 0.2 s of the cuts' nominal 58 / 100 s).
# Camera (by geometry on the footage + overlaying the sim robot on it at 3-4 times per clip; an estimate, not a survey):
#   vertical field of view 39.4 deg (a phone's main camera at 1080p), height 1.4 m, pitched down 12.7 deg (horizon at y = 200 of 1080),
#   the robot 4.0 m away at the start of the sideways clip and 5.3 m at the start of the turn clip;
#   per clip the panel pixel of the floor point under the pelvis and the heading off the camera axis: vy (408, 375) 50 deg,
#   wz (211, 328) 38 deg (= 50 - the bag's 12 deg of yaw between the clips: the two clips agree on one camera).
set -euo pipefail
cd "$(dirname "$0")/.."
PY=${PY:-$HOME/miniconda3/envs/tv/bin/python}
RUN=lm7t_enc02_uni; BAG=$HOME/robot_bags/bag_2026-11-24_114159_balance_$RUN; OUT=${OUT:-$HOME/Videos}
r() {   # r <footage> <offset> <u,v,face> <out name>
  MUJOCO_GL=egl "$PY" tools/replay_video.py "real robot · camera footage=video:$1@$2" \
    "real robot · its recorded joints, played back=bag:$BAG" "simulation · same commands, our encoder guess (P6)=logs/replay/vid_${RUN}_P6" \
    --t0 "$2" --fps 30 --fovy 39.4 --fixed-cam="1.4,12.7,$3" --series-start 1 --out "$OUT/$4" 2>&1 | grep -v "^\[render\]"
}
r "$HOME/Videos/${RUN}_vy.mp4" 57.93 "408,375,50" "real_vs_sim_${RUN}_walking_sideways.mp4"
r "$HOME/Videos/${RUN}_wz.mp4" 99.80 "211,328,38" "real_vs_sim_${RUN}_turning_in_place.mp4"
