#!/usr/bin/env bash
# Bring up the RealSense D455, the ArUco detector, and RViz (raw + detection).
#
#     ros2_ws/bringup/launch_aruco.sh                 # twin domain (0)
#     MITT_VEHICLE=3 ros2_ws/bringup/launch_aruco.sh  # vehicle 3, domain 13
#
# Options (environment variables):
#     NO_RVIZ=1                    camera + detector only; wait for Ctrl-C
#     ARUCO_PARAMS=/path/to.yaml   default: src/mitt_perception/config/aruco.yaml
#
# Same pattern as launch_sensors_all.sh: works before colcon build, falls back
# to the source tree. The detector's settings (marker id, marker_length, topics)
# live in config/aruco.yaml, not here.
#
# Closing RViz or pressing Ctrl-C stops every node this script started.

_here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(dirname "${_here}")"
PKG="${WS}/src/mitt_perception"
RVIZ_CONFIG="${PKG}/rviz/aruco.rviz"
DETECTOR_SCRIPT="${PKG}/scripts/aruco_detector.py"

# setup_env.sh is written for interactive shells and reads unset variables,
# so it is sourced before `set -u`.
# shellcheck source=../setup_env.sh
source "${WS}/setup_env.sh"
set -uo pipefail

NO_RVIZ="${NO_RVIZ:-0}"
ARUCO_PARAMS="${ARUCO_PARAMS:-${PKG}/config/aruco.yaml}"

# -- Preflight: refuse with the reason rather than start half the pipeline ---
problems=()
lsusb 2>/dev/null | grep -q "8086:0b5c" || \
  problems+=("RealSense D455 (8086:0b5c) not on USB. Re-seat the USB-C end, use a USB 3 port, then lsusb | grep 0b5c")
[ -f /etc/udev/rules.d/99-realsense-libusb.rules ] || \
  problems+=("udev rule missing: /etc/udev/rules.d/99-realsense-libusb.rules (librealsense config/99-realsense-libusb.rules)")
ros2 pkg prefix realsense2_camera >/dev/null 2>&1 || \
  problems+=("package realsense2_camera not installed. sudo apt install ros-humble-realsense2-camera ros-humble-librealsense2*")
python3 -c "import cv2; cv2.aruco" 2>/dev/null || \
  problems+=("OpenCV with aruco not importable. sudo apt install python3-opencv")
[ -f "${ARUCO_PARAMS}" ] || problems+=("detector params ${ARUCO_PARAMS} missing")
if [ "${NO_RVIZ}" != 1 ]; then
  command -v rviz2 >/dev/null || problems+=("rviz2 not installed. sudo apt install ros-humble-rviz2")
  [ -f "${RVIZ_CONFIG}" ] || problems+=("RViz config ${RVIZ_CONFIG} is missing")
fi
# Prefer the installed detector; fall back to the source tree.
if ros2 pkg executables mitt_perception 2>/dev/null | grep -q aruco_detector.py; then
  DETECTOR_CMD=(ros2 run mitt_perception aruco_detector.py)
elif [ -f "${DETECTOR_SCRIPT}" ]; then
  DETECTOR_CMD=(python3 "${DETECTOR_SCRIPT}")
else
  problems+=("aruco_detector.py not found at ${DETECTOR_SCRIPT}")
fi

if [ ${#problems[@]} -gt 0 ]; then
  echo "[aruco] NOT STARTING:" >&2
  for p in "${problems[@]}"; do echo "[aruco]   - ${p}" >&2; done
  exit 1
fi

# -- Process handling ------------------------------------------------------
LOG_DIR="$(mktemp -d "${TMPDIR:-/tmp}/mitt_aruco.XXXXXX")"
pids=()

start() {  # start NAME CMD... : own process group, output to $LOG_DIR/NAME.log
  local name="$1"; shift
  setsid "$@" >"${LOG_DIR}/${name}.log" 2>&1 &
  pids+=("$!")
  echo "[aruco] ${name}: pid $! (log ${LOG_DIR}/${name}.log)"
}

cleaned=0
cleanup() {
  [ "${cleaned}" = 1 ] && return
  cleaned=1
  echo "[aruco] stopping..."
  for pid in "${pids[@]}"; do kill -INT -- "-${pid}" 2>/dev/null; done
  # realsense2_camera_node can take >5 s to release the device on SIGINT.
  for _ in $(seq 100); do
    alive=0
    for pid in "${pids[@]}"; do kill -0 "${pid}" 2>/dev/null && alive=1; done
    [ "${alive}" = 0 ] && break
    sleep 0.1
  done
  for pid in "${pids[@]}"; do kill -KILL -- "-${pid}" 2>/dev/null; done
  echo "[aruco] stopped. Logs: ${LOG_DIR}"
}
trap cleanup EXIT
trap 'exit 130' INT TERM

# -- Camera: RealSense defaults -> /camera/camera/color/image_raw ------------
start camera ros2 launch realsense2_camera rs_launch.py

# -- Detector ----------------------------------------------------------------
start aruco "${DETECTOR_CMD[@]}" --ros-args -r __node:=aruco_detector \
  --params-file "${ARUCO_PARAMS}"

# -- Wait for the topics, so a dead node is reported here, not as an empty RViz.
# --no-daemon: a ros2 daemon left over from a shell without ROS_LOCALHOST_ONLY
# cannot see these nodes and would make this wait time out.
echo "[aruco] waiting for /camera/camera/color/image_raw and /aruco/debug_image ..."
ok=0
for _ in $(seq 20); do
  for pid in "${pids[@]}"; do
    if ! kill -0 "${pid}" 2>/dev/null; then
      echo "[aruco] a node exited during start-up. Last lines of each log:" >&2
      tail -n 5 "${LOG_DIR}"/*.log >&2
      exit 1
    fi
  done
  if grep -q "No RealSense devices were found" "${LOG_DIR}/camera.log" 2>/dev/null; then
    echo "[aruco] the driver cannot open the D455 (USB dropped?). lsusb | grep 0b5c" >&2
    exit 1
  fi
  topics="$(ros2 topic list --no-daemon 2>/dev/null)"
  if grep -qx /camera/camera/color/image_raw <<<"${topics}" && \
     grep -qx /aruco/debug_image <<<"${topics}"; then ok=1; break; fi
  sleep 1
done
if [ "${ok}" != 1 ]; then
  echo "[aruco] topics did not appear within 20 s. Logs: ${LOG_DIR}" >&2
  tail -n 5 "${LOG_DIR}"/*.log >&2
  exit 1
fi
echo "[aruco] up: /camera/camera/color/image_raw  /aruco/detected  /aruco/pose  /aruco/debug_image  (ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0})"

# -- RViz in the foreground; closing it ends the script ---------------------
if [ "${NO_RVIZ}" = 1 ]; then
  echo "[aruco] NO_RVIZ=1 - Ctrl-C to stop."
  wait
else
  rviz2 -d "${RVIZ_CONFIG}" >"${LOG_DIR}/rviz.log" 2>&1
fi
