#!/usr/bin/env bash
# r2s_sea_build.sh -- build a SECOND real2sim copy of the sim: unitree_mujoco/simulate_r2s_sea/build/unitree_mujoco (2026-11-30 night).
# Source = the r2s copy's own patched sources (simulate_r2s/src, built by tools/r2s_sim_build.sh: gear loss, flex, play, gain, stiction)
# + ONE addition, a DAMPED SERIES COMPLIANCE between the motor (its encoder) and the link (env SIM_SEA="<idx>:<k>:<D>:<stop>,..."):
#     the rotor taken as massless, the motor's PD torque passes through a spring 1/k (Nm/rad) and a damper D (Nm s/rad) to the link:
#         tau_PD(theta_m, theta_m') = K delta + D delta' = tau_link,     theta_m = q + delta   (the encoder sits on the motor side)
#     with tau0 = the PD torque at delta = 0:   (kd + D) delta' = tau0 - (kp + K) delta,    integrated implicitly on the 2 ms frame,
#     |delta| <= stop (a sole that has bottomed out / a linkage at its end; stop <= 0 = none); reported q = true q + delta.
#   Statically the same as SIM_FLEX (reported q = true q + k tau), but the deflection is a STATE with its own damping instead of a 20 ms
#   low-pass of the torque, and it can saturate. Worked: ankle roll kp 40, kd 2, k 0.006 (K 167), D 0 -> delta follows tau0 with the time
#   constant (kd + D) / (kp + K) = 2 / 207 = 9.7 ms; D 20 -> 106 ms; 20 Nm on the joint -> delta 0.12 rad unless the stop is lower.
# The exam's sims (simulate/build and simulate_r2s/build) are not touched: tools/replay_run.sh --sea picks this binary for that replay
# only. With SIM_SEA unset this copy must reproduce simulate_r2s bit for bit (checked after the build: tools/plant_fit_cl.py eval of
# the same vector on both binaries, state.bin identical).
set -euo pipefail
M="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"; S="$M/simulate_r2s"; R="$M/simulate_r2s_sea"
[[ -f "$S/src/unitree_sdk2_bridge.h" ]] || { echo "FATAL: $S/src missing (tools/r2s_sim_build.sh first)"; exit 1; }
grep -q 'flex_init_' "$S/src/unitree_sdk2_bridge.h" || { echo "FATAL: $S/src is not the patched r2s source"; exit 1; }
rm -rf "$R/src"; mkdir -p "$R"; cp -r "$S/src" "$R/src"; cp "$S/CMakeLists.txt" "$R/"; cp "$S/config.yaml" "$R/"
[[ -e "$R/mujoco" ]] || ln -s ../simulate/mujoco "$R/mujoco"
python3 - "$R/src/unitree_sdk2_bridge.h" <<'PY'
import sys
p = sys.argv[1]; s = open(p).read()
# 1. parse SIM_SEA together with SIM_FLEX / SIM_PLAY (once, before the first PD)
old = '            parse("SIM_FLEX", flex_k_, fon); parse("SIM_PLAY", play_b_, pon);\n'
new = '''            parse("SIM_FLEX", flex_k_, fon); parse("SIM_PLAY", play_b_, pon);
            // SEA copy (2026-11-30 night): SIM_SEA = "idx:k:D:stop,..." (rad/Nm, Nm s/rad, rad)
            sea_k_.assign(num_motor_, 0.0); sea_d_.assign(num_motor_, 0.0); sea_max_.assign(num_motor_, 0.0); sea_off_.assign(num_motor_, 0.0);
            bool son = false;
            if (const char* e = std::getenv("SIM_SEA")) {
                std::string str(e); size_t pos = 0;
                while (pos < str.size()) {
                    size_t c = str.find(',', pos); if (c == std::string::npos) c = str.size();
                    int idx = -1; double k = 0.0, dd = 0.0, mx = 0.0;
                    if (std::sscanf(str.substr(pos, c - pos).c_str(), "%d:%lf:%lf:%lf", &idx, &k, &dd, &mx) >= 2 && idx >= 0 && idx < num_motor_ && k > 0.0) {
                        sea_k_[idx] = k; sea_d_[idx] = std::max(0.0, dd); sea_max_[idx] = mx; son = true;
                        std::fprintf(stderr, "[SEA] motor %d: k %.6f rad/Nm (K %.1f Nm/rad), D %.3f Nm s/rad, stop %.4f rad\\n", idx, k, 1.0 / k, sea_d_[idx], mx);
                    }
                    pos = c + 1;
                }
            }
            { std::lock_guard<std::mutex> lk(enc_mtx_); sea_on_ = son; }
'''
assert s.count(old) == 1, "parse"
s = s.replace(old, new)
# 2. the SEA step right after the motor gain (the play / loss / stiction / flex steps follow as in the r2s copy)
old = '        for (int i = 0; i < 12 && i < num_motor_; i++) mj_data_->ctrl[i] *= gn[grp[i]];\n'
new = '''        for (int i = 0; i < 12 && i < num_motor_; i++) mj_data_->ctrl[i] *= gn[grp[i]];
        // SEA copy (2026-11-30 night): DAMPED SERIES COMPLIANCE (see tools/r2s_sea_build.sh). pd_raw closed the PD on q + offsets, which
        // held the last deflection d0, so tau0 = ctrl + g kp d0 (g = the motor gain above). Implicit Euler on the frame h:
        //     d1 = (d0 + h tau0 / (g kd + D)) / (1 + h (g kp + K) / (g kd + D)),   |d1| <= stop,   tau_link = tau0 - g kp d1 - g kd (d1 - d0) / h
        if (sea_on_) {
            std::lock_guard<std::mutex> lk(enc_mtx_);
            const double h = mj_model_->opt.timestep;
            for (int i = 0; i < num_motor_; i++) {
                if (sea_k_[i] <= 0.0) continue;
                const double g = i < 12 ? gn[grp[i]] : 1.0;
                const double kp = msg.motor_cmd()[i].kp() * g, kd = msg.motor_cmd()[i].kd() * g;
                const double K = 1.0 / sea_k_[i], D = sea_d_[i], c = kd + D;
                const double d0 = sea_off_[i];
                const double tau0 = mj_data_->ctrl[i] + kp * d0;
                double d1 = c > 1e-9 ? (d0 + h * tau0 / c) / (1.0 + h * (kp + K) / c) : tau0 / (kp + K);
                if (sea_max_[i] > 0.0) d1 = std::max(-sea_max_[i], std::min(sea_max_[i], d1));
                sea_off_[i] = d1;
                mj_data_->ctrl[i] = tau0 - kp * d1 - kd * (d1 - d0) / h;
            }
        }
'''
assert s.count(old) == 1, "gain"
s = s.replace(old, new)
# 3. state + the encoder path: the deflection is part of what the encoder reports
for old, new in (
    ("    bool flex_init_ = false, flex_on_ = false, play_on_ = false;\n",
     "    bool flex_init_ = false, flex_on_ = false, play_on_ = false, sea_on_ = false;\n    std::vector<double> sea_k_, sea_d_, sea_max_, sea_off_;\n"),
    ("    bool encoder_offsets_on() const { return enc_on_.load(std::memory_order_acquire) || flex_on_ || play_on_; }",
     "    bool encoder_offsets_on() const { return enc_on_.load(std::memory_order_acquire) || flex_on_ || play_on_ || sea_on_; }"),
    ("        if (!flex_on_ && !play_on_) return enc_offset_;\n",
     "        if (!flex_on_ && !play_on_ && !sea_on_) return enc_offset_;\n"),
    ("        for (int i = 0; i < num_motor_; i++) o[i] = (i < (int)enc_offset_.size() ? enc_offset_[i] : 0.0) + flex_off_[i] + play_off_[i];\n",
     "        for (int i = 0; i < num_motor_; i++) o[i] = (i < (int)enc_offset_.size() ? enc_offset_[i] : 0.0) + flex_off_[i] + play_off_[i] + (sea_on_ ? sea_off_[i] : 0.0);\n")):
    assert s.count(old) == 1, old
    s = s.replace(old, new)
open(p, "w").write(s)
PY
mkdir -p "$R/build"; cd "$R/build"; cmake .. -DCMAKE_BUILD_TYPE=Release > cmake.log 2>&1; nice -n 10 make -j8 unitree_mujoco > make.log 2>&1 || { tail -20 make.log; exit 1; }
ls -la "$R/build/unitree_mujoco"
