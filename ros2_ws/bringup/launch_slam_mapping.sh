#!/usr/bin/env bash
# Everything for a SLAM mapping run on the real vehicle, from one terminal:
# camera + ArUco (steering angle), the vehicle (agent, controllers, LiDAR,
# marker_steering), F710 teleop, slam_toolbox + EKF, and RViz on the map.
#
#     ros2_ws/bringup/launch_slam_mapping.sh                 # vehicle 3
#     MAP_NAME=hallway ros2_ws/bringup/launch_slam_mapping.sh
#
# Options (environment variables):
#     MITT_VEHICLE=3               vehicle number (domain 10 + N). Default 3.
#     DBW_PORT=/dev/ttyACM0        Teensy. Default /dev/mitt_dbw, else /dev/ttyACM0
#     CAMERA=0                     skip the D455 + ArUco. Then nothing measures the
#                                  steering angle: drive with the FlySky in MANUAL
#                                  (CH6 1500), not the F710.
#     TELEOP=0                     skip the F710 teleop
#     BAG=1                        also record a bag in ~/bags (for the report)
#     MAP_NAME=name                map file name; default vehicle<N>_<date-time>
#     SAVE_ON_EXIT=0               do not save the map when this script stops
#     NO_RVIZ=1                    no RViz; wait for Ctrl-C
#     DRY_RUN=1                    run the checks and print the commands only
#
# Then: CH5 1000 (Teensy), CH6 1000 -> 1500 (arm) -> 2000 (AUTO), hold LB on
# the F710 and drive slowly. slam_toolbox adds a scan only after 0.2 m or
# 0.2 rad of odometry, so a car that has not moved draws nothing new. Close the
# loop back at the start point.
#
# Closing RViz or pressing Ctrl-C saves the map (unless SAVE_ON_EXIT=0) to
# ros2_ws/src/mitt_navigation/maps/<MAP_NAME>.{pgm,yaml}, then stops every
# process this script started. Plug the LiDAR in before starting: its driver
# does not recover from a USB re-plug.
#
# Every process runs with ROS_LOCALHOST_ONLY=0. setup_env.sh sets 1, but the
# micro-ROS agent ignores the variable and processes with different values do
# not see each other (measured 2026-12-19). ROS_DOMAIN_ID still isolates the
# vehicle. Other terminals that look at this run need the same two settings:
#     MITT_VEHICLE=3 source ros2_ws/setup_env.sh; export ROS_LOCALHOST_ONLY=0

_here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(dirname "${_here}")"
RVIZ_CONFIG="${WS}/resources/vehicle3.rviz"
MAP_DIR="${WS}/src/mitt_navigation/maps"

export MITT_VEHICLE="${MITT_VEHICLE:-3}"
# setup_env.sh is written for interactive shells and reads unset variables,
# so it is sourced before `set -u`.
# shellcheck source=../setup_env.sh
source "${WS}/setup_env.sh"
set -uo pipefail
export ROS_LOCALHOST_ONLY=0

if [ -z "${DBW_PORT:-}" ]; then
  if [ -e /dev/mitt_dbw ]; then DBW_PORT=/dev/mitt_dbw; else DBW_PORT=/dev/ttyACM0; fi
fi
CAMERA="${CAMERA:-1}"
TELEOP="${TELEOP:-1}"
BAG="${BAG:-0}"
NO_RVIZ="${NO_RVIZ:-0}"
SAVE_ON_EXIT="${SAVE_ON_EXIT:-1}"
DRY_RUN="${DRY_RUN:-0}"
MAP_NAME="${MAP_NAME:-vehicle${MITT_VEHICLE}_$(date +%Y%m%d-%H%M%S)}"

# -- Preflight: refuse with the reason rather than start half a vehicle -----
problems=()
warnings=()
[ "${ROS_DOMAIN_ID:-}" = "$((10 + MITT_VEHICLE))" ] || \
  problems+=("ROS_DOMAIN_ID is '${ROS_DOMAIN_ID:-unset}', not $((10 + MITT_VEHICLE)). MITT_VEHICLE must be 1, 2, 3 or 88")
[ -e "${DBW_PORT}" ] || problems+=("Teensy port ${DBW_PORT} does not exist. Plug it in, or DBW_PORT=/dev/ttyACMn")
[ -e /dev/mitt_lidar ] || problems+=("/dev/mitt_lidar does not exist. Plug the LiDAR in (lsusb | grep 10c4:ea60)")
for port in "${DBW_PORT}" /dev/mitt_lidar; do
  if [ -e "${port}" ] && command -v fuser >/dev/null && fuser "${port}" >/dev/null 2>&1; then
    problems+=("${port} is already open by another process (a running real.launch.py or launch_lidar.sh?): fuser -v ${port}")
  fi
done
if [ "${CAMERA}" = 1 ]; then
  lsusb 2>/dev/null | grep -q "8086:0b5c" || \
    problems+=("RealSense D455 (8086:0b5c) not on USB. Plug it into a USB 3 port, or CAMERA=0 to map with the FlySky in MANUAL")
  ros2 pkg prefix mitt_perception >/dev/null 2>&1 || problems+=("mitt_perception is not built: colcon build --symlink-install")
  [ -f "${HOME}/.ros/mitt_marker_steering_center.yaml" ] || \
    warnings+=("no straight-ahead pose saved: wheels straight, then ros2 service call /marker_steering/set_center std_srvs/srv/Trigger")
fi
if [ "${TELEOP}" = 1 ] && [ ! -e /dev/input/js0 ]; then
  warnings+=("no joystick at /dev/input/js0: plug in the F710 dongle and press its Logitech button (the FlySky still works)")
fi
for pkg in mitt_bringup mitt_navigation mitt_control slam_toolbox robot_localization nav2_map_server; do
  ros2 pkg prefix "${pkg}" >/dev/null 2>&1 || problems+=("package ${pkg} not found. colcon build --symlink-install, or sudo apt install ros-humble-${pkg//_/-}")
done
if [ "${NO_RVIZ}" != 1 ]; then
  command -v rviz2 >/dev/null || problems+=("rviz2 not installed. sudo apt install ros-humble-rviz2")
  [ -f "${RVIZ_CONFIG}" ] || problems+=("RViz config ${RVIZ_CONFIG} is missing")
fi

for w in "${warnings[@]}"; do echo "[slam] warning: ${w}" >&2; done
if [ ${#problems[@]} -gt 0 ]; then
  echo "[slam] NOT STARTING:" >&2
  for p in "${problems[@]}"; do echo "[slam]   - ${p}" >&2; done
  [ "${DRY_RUN}" = 1 ] || exit 1
fi

# -- The commands -------------------------------------------------------------
CMD_ARUCO=(ros2 launch mitt_perception aruco.launch.py rviz:=false)
CMD_VEHICLE=(ros2 launch mitt_bringup real.launch.py "vehicle:=${MITT_VEHICLE}"
             "dbw_port:=${DBW_PORT}" camera:=false rviz:=false)
CMD_TELEOP=(ros2 launch mitt_control teleop.launch.py use_sim_time:=false)
CMD_SLAM=(ros2 launch mitt_navigation slam.launch.py use_sim_time:=false)
BAG_DIR="${HOME}/bags/${MAP_NAME}"
CMD_BAG=(ros2 bag record -o "${BAG_DIR}" /scan /tf /tf_static /imu/data /map
         /mitt/dbw/status /odometry/filtered /ackermann_steering_controller/odometry)
CMD_RVIZ=(rviz2 -d "${RVIZ_CONFIG}" -f map)
# map_saver_cli waits only 2 s for /map by default. A new process discovering the
# others over Wi-Fi DDS can take longer, so the save failed on 2026-12-20 (basement5).
CMD_SAVE=(ros2 run nav2_map_server map_saver_cli -f "${MAP_DIR}/${MAP_NAME}"
          --ros-args -p save_map_timeout:=15.0)

if [ "${DRY_RUN}" = 1 ]; then
  echo "[slam] DRY_RUN: ROS_DOMAIN_ID=${ROS_DOMAIN_ID} ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY}"
  [ "${CAMERA}" = 1 ] && echo "  ${CMD_ARUCO[*]}"
  echo "  ${CMD_VEHICLE[*]}"
  [ "${TELEOP}" = 1 ] && echo "  ${CMD_TELEOP[*]}"
  echo "  ${CMD_SLAM[*]}"
  [ "${BAG}" = 1 ] && echo "  ${CMD_BAG[*]}"
  [ "${NO_RVIZ}" != 1 ] && echo "  ${CMD_RVIZ[*]}"
  [ "${SAVE_ON_EXIT}" = 1 ] && echo "  on exit: ${CMD_SAVE[*]}"
  exit 0
fi

# -- Process handling ------------------------------------------------------
LOG_DIR="$(mktemp -d "${TMPDIR:-/tmp}/mitt_slam.XXXXXX")"
pids=()
slam_started=0

start() {  # start NAME CMD... : own process group, output to $LOG_DIR/NAME.log
  local name="$1"; shift
  setsid "$@" >"${LOG_DIR}/${name}.log" 2>&1 &
  pids+=("$!")
  echo "[slam] ${name}: pid $! (log ${LOG_DIR}/${name}.log)"
}

save_map() {
  [ "${SAVE_ON_EXIT}" = 1 ] && [ "${slam_started}" = 1 ] || return
  mkdir -p "${MAP_DIR}"
  echo "[slam] saving the map to ${MAP_DIR}/${MAP_NAME}.{pgm,yaml} ..."
  if timeout 30 "${CMD_SAVE[@]}" >"${LOG_DIR}/map_saver.log" 2>&1; then
    echo "[slam] map saved: ${MAP_DIR}/${MAP_NAME}.yaml"
  else
    echo "[slam] map NOT saved (log ${LOG_DIR}/map_saver.log). Save by hand next time" \
         "before stopping: ${CMD_SAVE[*]}" >&2
    [ "${BAG}" = 1 ] && echo "[slam] the bag ${BAG_DIR} has /map: play it and run the" \
                             "same command to recover the map" >&2
  fi
}

cleaned=0
cleanup() {
  [ "${cleaned}" = 1 ] && return
  cleaned=1
  save_map
  echo "[slam] stopping..."
  for pid in "${pids[@]}"; do kill -INT -- "-${pid}" 2>/dev/null; done
  # The RealSense driver can take >5 s to release the device on SIGINT.
  for _ in $(seq 150); do
    alive=0
    for pid in "${pids[@]}"; do kill -0 "${pid}" 2>/dev/null && alive=1; done
    [ "${alive}" = 0 ] && break
    sleep 0.1
  done
  for pid in "${pids[@]}"; do kill -KILL -- "-${pid}" 2>/dev/null; done
  echo "[slam] stopped. Logs: ${LOG_DIR}"
}
trap cleanup EXIT
trap 'exit 130' INT TERM

wait_for() {  # wait_for SECONDS TOPIC... : every topic listed, or report and exit
  local secs="$1"; shift
  echo "[slam] waiting for $* ..."
  for _ in $(seq "${secs}"); do
    for pid in "${pids[@]}"; do
      if ! kill -0 "${pid}" 2>/dev/null; then
        echo "[slam] a process exited during start-up. Last lines of each log:" >&2
        tail -n 8 "${LOG_DIR}"/*.log >&2
        exit 1
      fi
    done
    local topics missing=0
    # --no-daemon: a daemon left over from a shell with ROS_LOCALHOST_ONLY=1
    # cannot see these nodes.
    topics="$(ros2 topic list --no-daemon 2>/dev/null)"
    for t in "$@"; do grep -qx "${t}" <<<"${topics}" || missing=1; done
    [ "${missing}" = 0 ] && return 0
    sleep 1
  done
  echo "[slam] $* did not all appear within ${secs} s. Last lines of each log:" >&2
  tail -n 8 "${LOG_DIR}"/*.log >&2
  exit 1
}

# -- Bring-up, in dependency order ------------------------------------------
if [ "${CAMERA}" = 1 ]; then
  start aruco "${CMD_ARUCO[@]}"
fi
start vehicle "${CMD_VEHICLE[@]}"
# marker_steering republishes the Teensy's status, so /mitt/dbw/status means
# agent + Teensy + marker_steering are all up; /scan means the LiDAR is.
wait_for 40 /mitt/dbw/status /scan /ackermann_steering_controller/odometry
[ "${CAMERA}" = 1 ] && wait_for 30 /aruco/pose
if [ "${TELEOP}" = 1 ]; then
  start teleop "${CMD_TELEOP[@]}"
fi
start slam "${CMD_SLAM[@]}"
slam_started=1
wait_for 30 /map /odometry/filtered
if [ "${BAG}" = 1 ]; then
  mkdir -p "$(dirname "${BAG_DIR}")"
  start bag "${CMD_BAG[@]}"
fi

echo "[slam] up (ROS_DOMAIN_ID=${ROS_DOMAIN_ID}, ROS_LOCALHOST_ONLY=0). Map name: ${MAP_NAME}"
echo "[slam] arm: CH5 1000, CH6 1000 -> 1500 -> 2000; hold LB and drive slowly; close the loop."
echo "[slam] save any time from another terminal: ${CMD_SAVE[*]}"

# -- RViz in the foreground on the map frame; closing it ends the run -------
if [ "${NO_RVIZ}" = 1 ]; then
  echo "[slam] NO_RVIZ=1 - Ctrl-C to save the map and stop."
  wait
else
  "${CMD_RVIZ[@]}" >"${LOG_DIR}/rviz.log" 2>&1
fi
