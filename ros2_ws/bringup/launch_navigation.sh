#!/usr/bin/env bash
# Localization on a saved map plus Nav2 planning on the real vehicle, from one
# terminal: camera + ArUco (steering angle), the vehicle (agent, controllers,
# LiDAR, marker_steering), F710 teleop, AMCL + EKF on the map, Nav2, and RViz.
#
#     ros2_ws/bringup/launch_navigation.sh                    # newest map in maps/
#     MAP=basement ros2_ws/bringup/launch_navigation.sh       # maps/basement.yaml
#     NAV2=0 ros2_ws/bringup/launch_navigation.sh             # localization only
#
# Options (environment variables):
#     MAP=name or /abs/path.yaml   map to localize on. A bare name is looked up in
#                                  ros2_ws/src/mitt_navigation/maps/. Default: the
#                                  newest .yaml there, except depot.yaml (the twin's).
#     MITT_VEHICLE=3               vehicle number (domain 10 + N). Default 3.
#     DBW_PORT=/dev/ttyACM0        Teensy. Default /dev/mitt_dbw, else /dev/ttyACM0
#     NAV2=0                       localization only, no planning
#     CAMERA=0                     skip the D455 + ArUco. Nothing then measures the
#                                  steering angle, so neither the F710 nor Nav2 can
#                                  steer: only the FlySky in MANUAL can.
#     TELEOP=0                     skip the F710 teleop
#     BAG=1                        also record a bag in ~/bags (for the report)
#     NAV2_TIMEOUT=30              seconds Nav2 gets to become active before it is
#                                  restarted
#     NAV2_RETRIES=3               Nav2 start attempts before giving up
#     RVIZ_CONFIG=/path.rviz       default: nav2_bringup's nav2_default_view.rviz
#     NO_RVIZ=1                    no RViz; wait for Ctrl-C
#     DRY_RUN=1                    run the checks and print the commands only
#
# Then, in RViz:
#   1. 2D Pose Estimate: click where the car really is, drag along its heading.
#      AMCL assumes nothing; until it has a pose there is no map frame. Nav2 is
#      started only once map -> odom exists, i.e. after this click.
#   2. Wait for "[nav] Nav2 is active" in this terminal.
#   3. Arm: CH5 1000, CH6 1000 -> 1500 -> 2000 (AUTO).
#   4. Nav2 Goal: a short straight goal first, at least 1 m from anything.
#      Holding LB on the F710 overrides Nav2; CH6 kill or the E-stop stops all.
#
# Nav2 is watched and restarted on its own. On vehicle 3 (Wi-Fi only, every
# process on ROS_LOCALHOST_ONLY=0) its bring-up once hung for good because one
# lifecycle reply was lost before discovery finished: "failed to send response
# to /controller_server/change_state (timeout)", 2026-12-20. If its lifecycle
# manager does not report "Managed nodes are active" within NAV2_TIMEOUT, or
# reports "Aborting bringup", or Nav2 exits, only Nav2 is stopped and started
# again; localization and the pose given above are kept. Each attempt logs to
# nav2_<n>.log.
#
# Closing RViz or pressing Ctrl-C stops every process this script started.
# Plug the LiDAR in before starting: its driver does not recover from a USB
# re-plug. Every process runs with ROS_LOCALHOST_ONLY=0, for the reason given in
# launch_slam_mapping.sh; other terminals that look at this run need
#     MITT_VEHICLE=3 source ros2_ws/setup_env.sh; export ROS_LOCALHOST_ONLY=0

_here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(dirname "${_here}")"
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
NAV2="${NAV2:-1}"
NAV2_TIMEOUT="${NAV2_TIMEOUT:-30}"
NAV2_RETRIES="${NAV2_RETRIES:-3}"
CAMERA="${CAMERA:-1}"
TELEOP="${TELEOP:-1}"
BAG="${BAG:-0}"
NO_RVIZ="${NO_RVIZ:-0}"
DRY_RUN="${DRY_RUN:-0}"
if [ -z "${RVIZ_CONFIG:-}" ]; then
  RVIZ_CONFIG="$(ros2 pkg prefix nav2_bringup 2>/dev/null)/share/nav2_bringup/rviz/nav2_default_view.rviz"
  [ -f "${RVIZ_CONFIG}" ] || RVIZ_CONFIG="${WS}/resources/vehicle${MITT_VEHICLE}.rviz"
fi

# -- Which map ------------------------------------------------------------------
if [ -z "${MAP:-}" ]; then
  MAP="$(ls -t "${MAP_DIR}"/*.yaml 2>/dev/null | grep -v '/depot\.yaml$' | head -1)"
elif [[ "${MAP}" != /* ]]; then
  MAP="${MAP_DIR}/${MAP%.yaml}.yaml"
fi

# -- Preflight: refuse with the reason rather than start half a vehicle -----
problems=()
warnings=()
[ "${ROS_DOMAIN_ID:-}" = "$((10 + MITT_VEHICLE))" ] || \
  problems+=("ROS_DOMAIN_ID is '${ROS_DOMAIN_ID:-unset}', not $((10 + MITT_VEHICLE)). MITT_VEHICLE must be 1, 2, 3 or 88")
if [ -z "${MAP}" ]; then
  problems+=("no map in ${MAP_DIR} yet (depot.yaml is the twin's). Map first (launch_slam_mapping.sh), or MAP=name / MAP=/abs/path.yaml")
elif [ ! -f "${MAP}" ]; then
  problems+=("map ${MAP} does not exist. ls ${MAP_DIR}")
fi
[ -e "${DBW_PORT}" ] || problems+=("Teensy port ${DBW_PORT} does not exist. Plug it in, or DBW_PORT=/dev/ttyACMn")
[ -e /dev/mitt_lidar ] || problems+=("/dev/mitt_lidar does not exist. Plug the LiDAR in (lsusb | grep 10c4:ea60)")
for port in "${DBW_PORT}" /dev/mitt_lidar; do
  if [ -e "${port}" ] && command -v fuser >/dev/null && fuser "${port}" >/dev/null 2>&1; then
    problems+=("${port} is already open by another process (a running real.launch.py or launch_*.sh?): fuser -v ${port}")
  fi
done
if [ "${CAMERA}" = 1 ]; then
  lsusb 2>/dev/null | grep -q "8086:0b5c" || \
    problems+=("RealSense D455 (8086:0b5c) not on USB. Plug it into a USB 3 port, or CAMERA=0 (then only the FlySky in MANUAL can steer)")
  ros2 pkg prefix mitt_perception >/dev/null 2>&1 || problems+=("mitt_perception is not built: colcon build --symlink-install")
  [ -f "${HOME}/.ros/mitt_marker_steering_center.yaml" ] || \
    warnings+=("no straight-ahead pose saved: wheels straight, then ros2 service call /marker_steering/set_center std_srvs/srv/Trigger")
fi
if [ "${TELEOP}" = 1 ] && [ ! -e /dev/input/js0 ]; then
  warnings+=("no joystick at /dev/input/js0: plug in the F710 dongle and press its Logitech button")
fi
pkgs=(mitt_bringup mitt_navigation mitt_control robot_localization nav2_bringup nav2_amcl nav2_map_server)
for pkg in "${pkgs[@]}"; do
  ros2 pkg prefix "${pkg}" >/dev/null 2>&1 || problems+=("package ${pkg} not found. colcon build --symlink-install, or sudo apt install ros-humble-${pkg//_/-}")
done
if [ "${NO_RVIZ}" != 1 ]; then
  command -v rviz2 >/dev/null || problems+=("rviz2 not installed. sudo apt install ros-humble-rviz2")
  [ -f "${RVIZ_CONFIG}" ] || problems+=("RViz config ${RVIZ_CONFIG} is missing")
fi

for w in "${warnings[@]}"; do echo "[nav] warning: ${w}" >&2; done
if [ ${#problems[@]} -gt 0 ]; then
  echo "[nav] NOT STARTING:" >&2
  for p in "${problems[@]}"; do echo "[nav]   - ${p}" >&2; done
  [ "${DRY_RUN}" = 1 ] || exit 1
fi

# -- The commands -------------------------------------------------------------
CMD_ARUCO=(ros2 launch mitt_perception aruco.launch.py rviz:=false)
CMD_VEHICLE=(ros2 launch mitt_bringup real.launch.py "vehicle:=${MITT_VEHICLE}"
             "dbw_port:=${DBW_PORT}" camera:=false rviz:=false)
CMD_TELEOP=(ros2 launch mitt_control teleop.launch.py use_sim_time:=false)
CMD_LOCALIZATION=(ros2 launch mitt_navigation localization.launch.py use_sim_time:=false
                  "map:=${MAP}")
CMD_NAV2=(ros2 launch mitt_navigation nav2.launch.py "vehicle:=${MITT_VEHICLE}" use_sim_time:=false)
BAG_DIR="${HOME}/bags/nav_$(date +%Y%m%d-%H%M%S)"
CMD_BAG=(ros2 bag record -o "${BAG_DIR}" /scan /tf /tf_static /imu/data /amcl_pose
         /mitt/dbw/status /odometry/filtered /plan /cmd_vel /goal_pose)
CMD_RVIZ=(rviz2 -d "${RVIZ_CONFIG}" -f map)

if [ "${DRY_RUN}" = 1 ]; then
  echo "[nav] DRY_RUN: ROS_DOMAIN_ID=${ROS_DOMAIN_ID} ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY}"
  [ "${CAMERA}" = 1 ] && echo "  ${CMD_ARUCO[*]}"
  echo "  ${CMD_VEHICLE[*]}"
  [ "${TELEOP}" = 1 ] && echo "  ${CMD_TELEOP[*]}"
  echo "  ${CMD_LOCALIZATION[*]}"
  [ "${BAG}" = 1 ] && echo "  ${CMD_BAG[*]}"
  [ "${NO_RVIZ}" != 1 ] && echo "  ${CMD_RVIZ[*]}"
  [ "${NAV2}" = 1 ] && echo "  after the 2D Pose Estimate (map -> odom): ${CMD_NAV2[*]}" &&
    echo "    restarted if not active within ${NAV2_TIMEOUT} s, up to ${NAV2_RETRIES} attempts"
  exit 0
fi

# Exits once TF has map -> odom, i.e. once AMCL has been given a pose.
WAIT_MAP_ODOM='
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
rclpy.init()
node = Node("wait_for_map_odom")
buf = Buffer()
listener = TransformListener(buf, node)
while rclpy.ok() and not buf.can_transform("map", "odom", Time()):
    rclpy.spin_once(node, timeout_sec=0.2)
rclpy.try_shutdown()
'

# -- Process handling ------------------------------------------------------
LOG_DIR="$(mktemp -d "${TMPDIR:-/tmp}/mitt_nav.XXXXXX")"
pids=()

start() {  # start NAME CMD... : own process group, output to $LOG_DIR/NAME.log
  local name="$1"; shift
  setsid "$@" >"${LOG_DIR}/${name}.log" 2>&1 &
  pids+=("$!")
  echo "[nav] ${name}: pid $! (log ${LOG_DIR}/${name}.log)"
}

cleaned=0
cleanup() {
  [ "${cleaned}" = 1 ] && return
  cleaned=1
  echo "[nav] stopping..."
  for pid in "${pids[@]}"; do kill -INT -- "-${pid}" 2>/dev/null; done
  # The RealSense driver can take >5 s to release the device on SIGINT.
  for _ in $(seq 150); do
    alive=0
    for pid in "${pids[@]}"; do kill -0 "${pid}" 2>/dev/null && alive=1; done
    [ "${alive}" = 0 ] && break
    sleep 0.1
  done
  for pid in "${pids[@]}"; do kill -KILL -- "-${pid}" 2>/dev/null; done
  echo "[nav] stopped. Logs: ${LOG_DIR}"
}
trap cleanup EXIT
trap 'exit 130' INT TERM

wait_for() {  # wait_for SECONDS TOPIC... : every topic listed, or report and exit
  local secs="$1"; shift
  echo "[nav] waiting for $* ..."
  for _ in $(seq "${secs}"); do
    for pid in "${pids[@]}"; do
      if ! kill -0 "${pid}" 2>/dev/null; then
        echo "[nav] a process exited during start-up. Last lines of each log:" >&2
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
  echo "[nav] $* did not all appear within ${secs} s. Last lines of each log:" >&2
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
start localization "${CMD_LOCALIZATION[@]}"
wait_for 30 /map /odometry/filtered /initialpose
if [ "${BAG}" = 1 ]; then
  mkdir -p "$(dirname "${BAG_DIR}")"
  start bag "${CMD_BAG[@]}"
fi

# RViz in the background now, so the pose can be given before Nav2 starts.
rviz_pid=""
if [ "${NO_RVIZ}" != 1 ]; then
  start rviz "${CMD_RVIZ[@]}"
  rviz_pid="${pids[-1]}"
fi
mapwait_pid=""
if [ "${NAV2}" = 1 ]; then
  start wait_map_odom python3 -c "${WAIT_MAP_ODOM}"
  mapwait_pid="${pids[-1]}"
fi

echo "[nav] up on map ${MAP} (ROS_DOMAIN_ID=${ROS_DOMAIN_ID}, ROS_LOCALHOST_ONLY=0)"
echo "[nav] 1. RViz '2D Pose Estimate': where the car is, dragged along its heading."
if [ "${NAV2}" = 1 ]; then
  echo "[nav] 2. Nav2 starts after that; wait for '[nav] Nav2 is active'."
  echo "[nav] 3. Arm: CH5 1000, CH6 1000 -> 1500 -> 2000.  4. RViz 'Nav2 Goal': short and straight first."
else
  echo "[nav] 2. Drive with the F710 (hold LB) and check the pose stays locked."
fi
[ "${NO_RVIZ}" = 1 ] && echo "[nav] NO_RVIZ=1 - Ctrl-C to stop."

# -- Nav2: start after the pose, watch, restart only Nav2 when stuck --------
nav2_attempt=0
nav2_pid=""
nav2_log=""
nav2_started_at=0
nav2_state=waiting   # waiting -> starting -> active, or gave_up

start_nav2() {
  nav2_attempt=$((nav2_attempt + 1))
  start "nav2_${nav2_attempt}" "${CMD_NAV2[@]}"
  nav2_pid="${pids[-1]}"
  nav2_log="${LOG_DIR}/nav2_${nav2_attempt}.log"
  nav2_started_at="$(date +%s)"
  nav2_state=starting
}

stop_group() {  # stop_group PID : SIGINT the process group, SIGKILL after 10 s
  kill -INT -- "-$1" 2>/dev/null
  for _ in $(seq 100); do
    kill -0 "$1" 2>/dev/null || return 0
    sleep 0.1
  done
  kill -KILL -- "-$1" 2>/dev/null
}

watch_nav2() {
  case "${nav2_state}" in
    waiting)
      if ! kill -0 "${mapwait_pid}" 2>/dev/null; then
        echo "[nav] pose received (map -> odom). Starting Nav2."
        start_nav2
      fi ;;
    starting)
      local why=""
      if grep -q "Managed nodes are active" "${nav2_log}" 2>/dev/null; then
        nav2_state=active
        echo "[nav] Nav2 is active (attempt ${nav2_attempt}). 'Nav2 Goal' works now."
        return
      elif grep -q "Aborting bringup" "${nav2_log}" 2>/dev/null; then
        why="its lifecycle manager aborted the bring-up"
      elif ! kill -0 "${nav2_pid}" 2>/dev/null; then
        why="it exited"
      elif [ $(( $(date +%s) - nav2_started_at )) -ge "${NAV2_TIMEOUT}" ]; then
        why="not active after ${NAV2_TIMEOUT} s"
        grep -q "failed to send response" "${nav2_log}" 2>/dev/null && \
          why="${why} (a lifecycle reply was lost)"
      fi
      [ -z "${why}" ] && return
      if [ "${nav2_attempt}" -ge "${NAV2_RETRIES}" ]; then
        nav2_state=gave_up
        echo "[nav] Nav2 did not come up in ${NAV2_RETRIES} attempts: ${why}." \
             "Logs: ${LOG_DIR}/nav2_*.log. Localization keeps running." >&2
        return
      fi
      echo "[nav] Nav2 attempt ${nav2_attempt}: ${why}. Restarting Nav2 only" \
           "(attempt $((nav2_attempt + 1))/${NAV2_RETRIES})..." >&2
      stop_group "${nav2_pid}"
      start_nav2 ;;
    active)
      if ! kill -0 "${nav2_pid}" 2>/dev/null; then
        nav2_state=gave_up
        echo "[nav] Nav2 exited while active. Log: ${nav2_log}" >&2
      fi ;;
  esac
}

# Runs until RViz is closed (or Ctrl-C with NO_RVIZ=1); the EXIT trap stops all.
while true; do
  if [ -n "${rviz_pid}" ] && ! kill -0 "${rviz_pid}" 2>/dev/null; then
    echo "[nav] RViz closed."
    break
  fi
  [ "${NAV2}" = 1 ] && watch_nav2
  sleep 1
done
