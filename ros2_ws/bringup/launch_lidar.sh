#!/usr/bin/env bash
# Bring up the LiDAR alone on the laptop and show it in RViz. launch_sensors_all.sh
# without the camera.
#
#     ros2_ws/bringup/launch_lidar.sh                    # twin domain (0)
#     MITT_VEHICLE=3 ros2_ws/bringup/launch_lidar.sh     # vehicle 3, domain 13
#
# Options (environment variables):
#     LIDAR_PORT=/dev/ttyUSB0      default: /dev/mitt_lidar, else /dev/ttyUSB0
#     NO_RVIZ=1                    LiDAR only; wait for Ctrl-C
#     LOCALHOST_ONLY=0             override the ROS_LOCALHOST_ONLY=1 that setup_env.sh
#                                  sets, to match terminals that run with 0 (the
#                                  vehicle stack does, for the micro-ROS agent)
#
# LiDAR only - no robot_state_publisher, no Teensy, no controllers, so RViz shows
# the scan in laser_link and scan_range_fix runs without the footprint mask (it
# needs the URDF's TF). Do not run it beside real.launch.py: that starts its own
# LiDAR driver on the same port. The node settings below are the ones in
# launch_sensors_all.sh, ros2_ws/README.md and real.launch.py; if one changes,
# change the others.
#
# The RPLIDAR spins only while its driver runs: the driver starts the motor and
# stops it on exit. Plug the LiDAR in before starting this; a driver that was
# running when the USB cable was re-seated keeps the dead port and never starts it.
#
# Closing RViz or pressing Ctrl-C stops every node this script started.

_here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(dirname "${_here}")"
RVIZ_CONFIG="${WS}/resources/lidar_only.rviz"
FIX_SCRIPT="${WS}/src/mitt_bringup/scripts/scan_range_fix.py"

# setup_env.sh is written for interactive shells and reads unset variables,
# so it is sourced before `set -u`.
# shellcheck source=../setup_env.sh
source "${WS}/setup_env.sh"
set -uo pipefail
if [ -n "${LOCALHOST_ONLY:-}" ]; then export ROS_LOCALHOST_ONLY="${LOCALHOST_ONLY}"; fi

if [ -z "${LIDAR_PORT:-}" ]; then
  if [ -e /dev/mitt_lidar ]; then LIDAR_PORT=/dev/mitt_lidar; else LIDAR_PORT=/dev/ttyUSB0; fi
fi
NO_RVIZ="${NO_RVIZ:-0}"

# -- Preflight: refuse with the reason rather than start half of it --------
problems=()
[ -e "${LIDAR_PORT}" ] || problems+=("LiDAR port ${LIDAR_PORT} does not exist. lsusb | grep 10c4:ea60, then LIDAR_PORT=/dev/ttyUSBn")
[ -e "${LIDAR_PORT}" ] && [ ! -r "${LIDAR_PORT}" -o ! -w "${LIDAR_PORT}" ] && \
  problems+=("no read/write on ${LIDAR_PORT}. sudo usermod -aG dialout \$USER, then log in again")
if [ -e "${LIDAR_PORT}" ] && command -v fuser >/dev/null && fuser "${LIDAR_PORT}" >/dev/null 2>&1; then
  problems+=("${LIDAR_PORT} is already open (real.launch.py or another driver?): fuser -v ${LIDAR_PORT}")
fi
ros2 pkg prefix rplidar_ros >/dev/null 2>&1 || problems+=("package rplidar_ros not installed. sudo apt install ros-humble-rplidar-ros")
if [ "${NO_RVIZ}" != 1 ]; then
  command -v rviz2 >/dev/null || problems+=("rviz2 not installed. sudo apt install ros-humble-rviz2")
  [ -f "${RVIZ_CONFIG}" ] || problems+=("RViz config ${RVIZ_CONFIG} is missing")
fi
# Prefer the installed scan_range_fix; fall back to the source tree so this
# works before anyone has run colcon build.
if ros2 pkg executables mitt_bringup 2>/dev/null | grep -q scan_range_fix.py; then
  FIX_CMD=(ros2 run mitt_bringup scan_range_fix.py)
elif [ -f "${FIX_SCRIPT}" ]; then
  FIX_CMD=(python3 "${FIX_SCRIPT}")
else
  problems+=("scan_range_fix.py not found at ${FIX_SCRIPT}")
fi

if [ ${#problems[@]} -gt 0 ]; then
  echo "[lidar] NOT STARTING:" >&2
  for p in "${problems[@]}"; do echo "[lidar]   - ${p}" >&2; done
  exit 1
fi

# -- Process handling ------------------------------------------------------
LOG_DIR="$(mktemp -d "${TMPDIR:-/tmp}/mitt_lidar.XXXXXX")"
pids=()

start() {  # start NAME CMD... : own process group, output to $LOG_DIR/NAME.log
  local name="$1"; shift
  setsid "$@" >"${LOG_DIR}/${name}.log" 2>&1 &
  pids+=("$!")
  echo "[lidar] ${name}: pid $! (log ${LOG_DIR}/${name}.log)"
}

cleaned=0
cleanup() {
  [ "${cleaned}" = 1 ] && return
  cleaned=1
  echo "[lidar] stopping..."
  # `ros2 run` is a wrapper around the real executable; signal the whole group.
  for pid in "${pids[@]}"; do kill -INT -- "-${pid}" 2>/dev/null; done
  for _ in $(seq 50); do
    alive=0
    for pid in "${pids[@]}"; do kill -0 "${pid}" 2>/dev/null && alive=1; done
    [ "${alive}" = 0 ] && break
    sleep 0.1
  done
  for pid in "${pids[@]}"; do kill -KILL -- "-${pid}" 2>/dev/null; done
  echo "[lidar] stopped. Logs: ${LOG_DIR}"
}
trap cleanup EXIT
trap 'exit 130' INT TERM

# -- LiDAR: driver -> /scan_raw -> scan_range_fix -> /scan --------------------
# angle_compensate:=false and the range fix are for firmware 1.20; why is in
# ros2_ws/README.md section 1. scan_range_fix also re-bins every scan to a fixed
# size, which slam_toolbox needs.
start lidar ros2 run rplidar_ros rplidar_node --ros-args \
  -p serial_port:="${LIDAR_PORT}" -p serial_baudrate:=115200 \
  -p frame_id:=laser_link -p angle_compensate:=false \
  -r scan:=/scan_raw
start scan_range_fix "${FIX_CMD[@]}"

# -- Wait for the topic, so a dead driver is reported here, not as an empty RViz
# --no-daemon: a daemon left over from a shell with another ROS_LOCALHOST_ONLY
# cannot see these nodes and would make this wait time out.
echo "[lidar] waiting for /scan ..."
ok=0
for _ in $(seq 15); do
  for pid in "${pids[@]}"; do
    if ! kill -0 "${pid}" 2>/dev/null; then
      echo "[lidar] a node exited during start-up. Last lines of each log:" >&2
      tail -n 5 "${LOG_DIR}"/*.log >&2
      exit 1
    fi
  done
  if ros2 topic list --no-daemon 2>/dev/null | grep -qx /scan; then ok=1; break; fi
  sleep 1
done
if [ "${ok}" != 1 ]; then
  echo "[lidar] /scan did not appear within 15 s. Logs: ${LOG_DIR}" >&2
  tail -n 5 "${LOG_DIR}"/*.log >&2
  exit 1
fi
echo "[lidar] up: /scan_raw  /scan  (ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}, ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY})"

# -- RViz in the foreground; closing it ends the script ---------------------
if [ "${NO_RVIZ}" = 1 ]; then
  echo "[lidar] NO_RVIZ=1 - Ctrl-C to stop."
  wait
else
  rviz2 -d "${RVIZ_CONFIG}" >"${LOG_DIR}/rviz.log" 2>&1
fi
