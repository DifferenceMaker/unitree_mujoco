#!/usr/bin/env python3
"""footage_sync.py <footage> <replay_plan.json> [--px x,y] [--out sheet.png] -- WHEN the camera footage starts on the replay clock (t = 0 at
the robot's POLICY SWITCH), for tools/replay_video.py's "label=video:<file>@<offset>" (real2sim videos, 2026-11-30).

1. The offset, from the clocks: the operator's webcam recorder (guvcview, .mkv) writes the file until it stops, so its mtime is the END
   of the recording on the workstation's clock, the same clock that stamps the tab logs:
        offset = (mtime - duration) - t_switch          (the replay t of the footage's first frame; t_switch from the plan)
2. The check, on a COMMANDED motion (no policy reaction time in it): before the switch MovementModule parks the arms with a cosine ramp
   over 2.7 s ("arm park: ramping the 14 arm targets", its stamp = the ramp start), blend = (1 - cos(pi tau / 2.7)) / 2, so 5 % of the
   1.36 rad swing is reached at tau = 0.39 s and 95 % at 2.31 s. This writes a 5 fps filmstrip of the robot's upper body around it
   (--px = the robot's chest pixel at the start) with the predicted span marked; the arms must start to drop at the first marked
   frame and be down by the second. 2026-11-30: the clock offset put the visible arm motion's midpoint within 0.1 s of the prediction
   on all three runs. Do NOT use the first step after a command as the clock: the real robot and the sim take different times to
   start stepping (that is a sim2real difference, not a clock error).
"""
import argparse
import datetime
import json
import os
import re
import subprocess


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("footage"); ap.add_argument("plan")
    ap.add_argument("--px", default="960,300", help="the robot's chest pixel in the footage at the start (filmstrip centre)")
    ap.add_argument("--out", default="", help="the filmstrip PNG (default: next to nothing, i.e. no filmstrip)")
    a = ap.parse_args()
    plan = json.load(open(a.plan))
    dur = float(subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", a.footage],
                               capture_output=True, text=True).stdout)
    mt = datetime.datetime.fromtimestamp(os.path.getmtime(a.footage))
    start = mt.hour * 3600 + mt.minute * 60 + mt.second + mt.microsecond * 1e-6 - dur
    off = start - plan["t_switch"]
    print(f"{os.path.basename(a.footage)}: {dur:.2f} s, ends {mt.time()} -> offset {off:+.2f} s (its first frame = replay t {off:+.2f}; "
          f"the switch at footage {-off:.2f} s)")
    ramp = None
    for line in open(plan["log"], errors="replace"):
        m = re.match(r"^(\d\d):(\d\d):(\d\d)\.(\d+) .*arm park: ramping the 14 arm targets.* over ([\d.]+) s", line)
        if m:
            ramp = (int(m.group(1)) * 3600 + int(m.group(2)) * 60 + int(m.group(3)) + float("0." + m.group(4)) - plan["t_switch"], float(m.group(5)))
    if ramp is None:
        print("no arm-park line in the tab log: check the offset on another commanded event"); return
    r0, T = ramp
    f0 = r0 - off
    print(f"arm park: ramp start replay {r0:+.2f} s = footage {f0:.2f} s; visible (5 .. 95 % of the swing) footage {f0 + 0.39:.2f} .. "
          f"{f0 + 2.31:.2f} s (+ ~0.1 s PD lag)")
    if a.out:
        x, y = (int(v) for v in a.px.split(","))
        a0 = f0 - 1.0
        subprocess.run(["ffmpeg", "-v", "error", "-y", "-ss", f"{a0:.2f}", "-t", "4.8", "-i", a.footage, "-vf",
                        f"fps=5,crop=360:300:{x - 180}:{y - 150},scale=240:200,drawtext=text='%{{pts\\:flt}}':x=4:y=4:fontcolor=yellow:fontsize=18,"
                        f"tile=6x4", "-frames:v", "1", a.out], check=True)
        print(f"filmstrip -> {a.out}: frame k at footage {a0:.2f} + 0.2 k s; the arms should start to drop at tile "
              f"{int(round((1.0 + 0.39) / 0.2))} and be down by tile {int(round((1.0 + 2.31) / 0.2))} (counting from 0)")


if __name__ == "__main__":
    main()
