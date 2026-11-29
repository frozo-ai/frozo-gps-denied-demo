#!/usr/bin/env bash
# Launch PX4 SITL with the SIH (Simulation-In-Hardware) quadrotor, headless.
#
# Why SIH and not Gazebo: on macOS 27 / Apple Silicon the Homebrew Gazebo
# formulae (osrf/simulation) ship bottles only for arm64_tahoe (macOS 26) and
# arm64_sequoia (macOS 15), so Gazebo would build 17 packages from source, and
# PX4 flags Apple-Silicon Gazebo as unstable. SIH runs in-process, natively,
# at 1.0x real time, and publishes exact ground truth.
#
# Env:
#   PX4_DIR   PX4-Autopilot checkout (default ~/PX4-Autopilot)
#
# MAVLink endpoints this brings up (PX4 v1.18.0, instance 0):
#   18570 -> 14550   GCS link
#   14580 -> 14540   offboard / companion API   <- mission control connects here
#   19450 -> 19410   SIH custom link, HIL_STATE_QUATERNION @25Hz <- GROUND TRUTH
set -euo pipefail

PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
R="$PX4_DIR/build/px4_sitl_default"
LOG="${PX4_SITL_LOG:-/tmp/px4run.log}"

[ -x "$R/bin/px4" ] || { echo "ERROR: px4 binary missing at $R/bin/px4 - run scripts/build_px4.sh" >&2; exit 1; }

pkill -f "bin/px4" 2>/dev/null || true
sleep 1
mkdir -p "$R/rootfs"

# Start every run from airframe defaults.
#
# PX4 autosaves parameter changes to rootfs/parameters.bson a few seconds after
# they are made, and the airframe file uses "param set-default", which does NOT
# override an explicitly saved value. One run that set SENS_EN_GPSSIM=0 therefore
# poisoned every later boot: the simulated GPS never started, so there was no fix,
# no home position, and the vehicle never reached "Ready for takeoff". Clearing the
# parameter file makes runs independent and reproducible.
if [ "${PX4_KEEP_PARAMS:-0}" != "1" ]; then
  rm -f "$R/rootfs/parameters.bson" "$R/rootfs/parameters_backup.bson"
fi

# px4 symlinks <workdir>/etc -> <rootfs_directory>, so the positional argument
# must BE the etc directory. Passing its parent makes rcS look for airframes one
# level too high and fail with "no autostart file found".
rm -f "$R/rootfs/etc"

cd "$PX4_DIR"
nohup env \
  PX4_SYS_AUTOSTART=10040 \
  PX4_SIMULATOR=sihsim \
  PX4_SIM_MODEL=quadx \
  "$R/bin/px4" "$R/etc" -s "etc/init.d-posix/rcS" -w "$R/rootfs" -d \
  > "$LOG" 2>&1 &

echo "PX4 SITL starting (pid $!), log: $LOG"
for _ in $(seq 1 60); do
  if grep -q "Ready for takeoff" "$LOG" 2>/dev/null; then
    echo "PX4 SITL ready (SIH quadrotor, real-time)."
    grep -E "init\] SIH|simulation loop|Simulation loop|speedup" "$LOG" | head -3 || true
    exit 0
  fi
  if grep -qE "ERROR \[px4\]|FATAL" "$LOG" 2>/dev/null; then
    echo "ERROR: PX4 failed to start. Last lines:" >&2; tail -20 "$LOG" >&2; exit 1
  fi
  sleep 1
done
echo "ERROR: PX4 did not report 'Ready for takeoff' within 60s. Last lines:" >&2
tail -20 "$LOG" >&2; exit 1
