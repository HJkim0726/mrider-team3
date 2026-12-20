#!/usr/bin/env bash
# Gate 5 (same launch, sim and hardware), the vehicle side, from one terminal.
#
#     ros2_ws/bringup/launch_gate5_real.sh
#
# Before: vehicle powered, Teensy USB, LiDAR USB and the D455 plugged in, wheels
# off the ground. Nothing drives: leave CH6 at 1000. About two minutes.
#
# It starts the vehicle the way the other launchers do (ArUco + real.launch.py
# vehicle:=3), waits for both controllers, records the same items
# launch_gate5_sim.sh records for the twin, compares them with the newest twin
# record, stops the vehicle, and leaves everything in one folder:
#
#   docs/build/evidence/vehicle3/gate5_launch_parity/<date-time>_real/
#     summary.md                    결과 요약 + 보고서 행 (twin과 비교 결과 포함)
#     compare.md / compare.json     twin 기록과 항목별 비교 (판정 PASS/FAIL/REVIEW)
#     nodes.txt topics.txt controllers.txt hardware_components.txt
#     hardware_interfaces.txt       ros2 node/topic/control 출력 (twin과 같은 형식)
#     controller_params.yaml        실차가 실제로 쓰는 ackermann_steering_controller 파라미터
#     controllers_file.yaml         ros2_control_node가 받은 컨트롤러 파일
#     robot_description_real.urdf   실차가 올린 URDF (robot_state_publisher에서)
#     urdf_compare.txt/.json        twin URDF와 차이를 <hardware>, <gazebo>, 그 밖으로 나눔
#     dbw_status.txt                /mitt/dbw/teensy_status, /mitt/dbw/status 한 개씩: Teensy 응답 증거
#     process_cmdlines.txt          ros2_control_node, micro_ros_agent의 실제 명령줄
#     env.txt                       git 커밋, 작업 트리, ROS 버전, 장치
#     logs/                         vehicle, aruco 실행 로그
#
# Options (environment variables):
#     MITT_VEHICLE=3     vehicle number (domain 10 + N). Default 3.
#     DBW_PORT=/dev/ttyACM0   Teensy. Default /dev/mitt_dbw, else /dev/ttyACM0
#     CAMERA=0           skip the D455 + ArUco. The controllers still come up; the
#                        steering angle in /mitt/dbw/status is then NaN.
#     SIM_DIR=path       twin record to compare with. Default: the newest *_sim
#                        folder next to this one.
#     KEEP=1             leave the vehicle running at the end; Ctrl-C stops it
#
# Compare again later, or with another twin record, without the car:
#     python3 ros2_ws/bringup/gate5_tools.py compare <..._sim> <..._real>
#
# Every process runs with ROS_LOCALHOST_ONLY=0, for the reason given in
# launch_slam_mapping.sh (the micro-ROS agent ignores the variable).

BRINGUP_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(dirname "${BRINGUP_DIR}")"
REPO="$(dirname "${WS}")"

export MITT_VEHICLE="${MITT_VEHICLE:-3}"
# setup_env.sh is written for interactive shells and reads unset variables,
# so it is sourced before `set -u`.
# shellcheck source=../setup_env.sh
source "${WS}/setup_env.sh" >/dev/null
set -uo pipefail
export ROS_LOCALHOST_ONLY=0

if [ -z "${DBW_PORT:-}" ]; then
  if [ -e /dev/mitt_dbw ]; then DBW_PORT=/dev/mitt_dbw; else DBW_PORT=/dev/ttyACM0; fi
fi
CAMERA="${CAMERA:-1}"
KEEP="${KEEP:-0}"
PARITY_DIR="${REPO}/docs/build/evidence/vehicle${MITT_VEHICLE}/gate5_launch_parity"
if [ -z "${SIM_DIR:-}" ]; then
  SIM_DIR="$(ls -d "${PARITY_DIR}"/*_sim 2>/dev/null | sort | tail -1)"
fi
STAMP="$(date +%Y%m%d-%H%M%S)"
OUT="${PARITY_DIR}/${STAMP}_real"
LOGS="${OUT}/logs"
TOOLS="${BRINGUP_DIR}/gate5_tools.py"
STEP=0
STEPS=5

say()  { echo "[gate5-real] $*"; }
step() { STEP=$((STEP + 1)); echo; echo "[gate5-real] ${STEP}/${STEPS} $*"; }
# ros2 control prints the state in color.
strip_ansi() { sed 's/\x1b\[[0-9;]*m//g'; }

# -- 1. Preflight: refuse with the reason rather than start half a vehicle ----
step "사전 점검"
problems=()
warnings=()
[ "${ROS_DOMAIN_ID:-}" = "$((10 + MITT_VEHICLE))" ] || \
  problems+=("ROS_DOMAIN_ID is '${ROS_DOMAIN_ID:-unset}', not $((10 + MITT_VEHICLE)). MITT_VEHICLE must be 1, 2, 3 or 88")
[ -e "${DBW_PORT}" ] || problems+=("Teensy 포트 ${DBW_PORT} 없음. USB 연결, 또는 DBW_PORT=/dev/ttyACMn")
[ -e /dev/mitt_lidar ] || problems+=("/dev/mitt_lidar 없음. LiDAR USB 연결 (lsusb | grep 10c4:ea60)")
for port in "${DBW_PORT}" /dev/mitt_lidar; do
  if [ -e "${port}" ] && command -v fuser >/dev/null && fuser "${port}" >/dev/null 2>&1; then
    problems+=("${port}를 다른 프로세스가 쓰는 중 (다른 터미널의 real.launch.py나 launch_*.sh?): fuser -v ${port}")
  fi
done
pkgs=(mitt_bringup mitt_hardware mitt_control micro_ros_agent rplidar_ros)
if [ "${CAMERA}" = 1 ]; then
  pkgs+=(mitt_perception realsense2_camera)
  lsusb 2>/dev/null | grep -q "8086:0b5c" || \
    problems+=("RealSense D455 (8086:0b5c)가 USB에 없음. USB 3 포트에 연결, 또는 CAMERA=0")
fi
for pkg in "${pkgs[@]}"; do
  ros2 pkg prefix "${pkg}" >/dev/null 2>&1 || problems+=("package ${pkg} not found (colcon build --symlink-install, or apt)")
done
if [ -z "${SIM_DIR}" ] || [ ! -f "${SIM_DIR}/nodes.txt" ]; then
  warnings+=("비교할 twin 기록이 없음 (${SIM_DIR:-없음}). 실차 기록만 남김. 나중에: launch_gate5_sim.sh 후 gate5_tools.py compare")
  SIM_DIR=""
fi
for w in "${warnings[@]}"; do say "경고: ${w}"; done
if [ ${#problems[@]} -gt 0 ]; then
  say "시작하지 않음:"
  for p in "${problems[@]}"; do say "  - ${p}"; done
  exit 1
fi
mkdir -p "${LOGS}"
say "증거 폴더: ${OUT#"${REPO}/"}"
[ -n "${SIM_DIR}" ] && say "비교할 twin 기록: ${SIM_DIR#"${REPO}/"}"
say "환경: ROS_DOMAIN_ID=${ROS_DOMAIN_ID}, ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY}, Teensy ${DBW_PORT}"
say "차는 움직이지 않음. CH6은 1000(정지)에 두세요."
# A daemon started from a shell with other settings sees nothing of this graph.
ros2 daemon stop >/dev/null 2>&1

{
  echo "date: $(date '+%Y-%m-%d %H:%M:%S %z')"
  echo "git commit: $(git -C "${REPO}" rev-parse --short HEAD) ($(git -C "${REPO}" rev-parse --abbrev-ref HEAD))"
  echo "git working tree:"
  git -C "${REPO}" status --short | sed 's/^/  /'
  echo "ROS_DISTRO=${ROS_DISTRO:-?} RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-?}"
  echo "MITT_VEHICLE=${MITT_VEHICLE} ROS_DOMAIN_ID=${ROS_DOMAIN_ID} ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY}"
  echo "Teensy: ${DBW_PORT} -> $(readlink -f "${DBW_PORT}")"
  echo "LiDAR: /dev/mitt_lidar -> $(readlink -f /dev/mitt_lidar)"
  echo "camera: $( [ "${CAMERA}" = 1 ] && echo 'D455 + ArUco (aruco.launch.py rviz:=false)' || echo 'off (CAMERA=0)')"
  echo "launch: ros2 launch mitt_bringup real.launch.py vehicle:=${MITT_VEHICLE} dbw_port:=${DBW_PORT} camera:=false rviz:=false"
  echo "compared with: ${SIM_DIR#"${REPO}/"}"
} >"${OUT}/env.txt"

# -- Process handling (as in launch_slam_mapping.sh) ----------------------------
pids=()
start() {  # start NAME CMD... : own process group, output to $LOGS/NAME.log
  local name="$1"; shift
  setsid "$@" >"${LOGS}/${name}.log" 2>&1 &
  pids+=("$!")
  say "  ${name}: pid $! (log ${LOGS#"${REPO}/"}/${name}.log)"
}
cleaned=0
cleanup() {
  [ "${cleaned}" = 1 ] && return
  cleaned=1
  [ ${#pids[@]} -eq 0 ] && return
  say "차 스택 정지 중..."
  for pid in "${pids[@]}"; do kill -INT -- "-${pid}" 2>/dev/null; done
  # The RealSense driver can take >5 s to release the device on SIGINT.
  for _ in $(seq 150); do
    alive=0
    for pid in "${pids[@]}"; do kill -0 "${pid}" 2>/dev/null && alive=1; done
    [ "${alive}" = 0 ] && break
    sleep 0.1
  done
  for pid in "${pids[@]}"; do kill -KILL -- "-${pid}" 2>/dev/null; done
  say "정지함. 로그: ${LOGS#"${REPO}/"}"
}
trap cleanup EXIT
trap 'exit 130' INT TERM

alive_or_die() {
  for pid in "${pids[@]}"; do
    if ! kill -0 "${pid}" 2>/dev/null; then
      say "프로세스가 시작 중에 종료됨. 각 로그 끝부분:"
      tail -n 12 "${LOGS}"/*.log
      exit 1
    fi
  done
}

# -- 2. Vehicle up -----------------------------------------------------------------
step "실차 시작 (vehicle:=${MITT_VEHICLE})"
[ "${CAMERA}" = 1 ] && start aruco ros2 launch mitt_perception aruco.launch.py rviz:=false
start vehicle ros2 launch mitt_bringup real.launch.py "vehicle:=${MITT_VEHICLE}" \
  "dbw_port:=${DBW_PORT}" camera:=false rviz:=false
say "  joint_state_broadcaster, ackermann_steering_controller가 active 될 때까지 대기 (최대 120초)"
say "  (mitt_hardware는 Teensy의 DbwStatus가 와야 활성화됨)"
ready=0
t_start=${SECONDS}
next_note=20
while [ $((SECONDS - t_start)) -lt 120 ]; do
  alive_or_die
  ctl="$(ros2 control list_controllers 2>/dev/null | strip_ansi)"
  # "] active" and not "inactive"
  if grep -Eq "^ackermann_steering_controller.*[[:space:]]active([[:space:]]|$)" <<<"${ctl}" && \
     grep -Eq "^joint_state_broadcaster.*[[:space:]]active([[:space:]]|$)" <<<"${ctl}"; then
    ready=1; break
  fi
  if [ $((SECONDS - t_start)) -ge ${next_note} ]; then
    say "  ... $((SECONDS - t_start))초"; next_note=$((next_note + 20))
  fi
  sleep 2
done
if [ "${ready}" != 1 ]; then
  say "컨트롤러가 active 되지 않음. vehicle 로그 끝부분:"
  tail -n 25 "${LOGS}/vehicle.log"
  say "확인: 차 전원과 Teensy USB, 펌웨어 도메인($((10 + MITT_VEHICLE))), 'DBW mode=' 로그 줄"
  exit 1
fi
say "  컨트롤러 active"

# -- 3. Snapshot (the same items as launch_gate5_sim.sh) -------------------------
step "실차가 실제로 띄운 것 기록"
snap() {  # snap FILE CMD... : stdout only (ros2cli's [INFO] lines go to the log), retried
  local file="$1"; shift
  for _ in 1 2 3; do
    "$@" 2>>"${LOGS}/snapshot_stderr.log" | strip_ansi >"${OUT}/${file}" && [ -s "${OUT}/${file}" ] && break
    sleep 2
  done
  say "  ${file}: $(wc -l <"${OUT}/${file}") lines"
}
# One discovery pass can miss nodes (seen on the vehicle over Wi-Fi DDS, 2026-12-21:
# controller_manager and twist_mux absent), so passes are merged until every node
# above the hardware-plugin line is seen, at least twice and at most four times.
core_nodes=(/controller_manager /ackermann_steering_controller /joint_state_broadcaster
            /robot_state_publisher /twist_mux)
snap_union() {  # snap_union FILE CMD...
  local file="$1"; shift
  local pass missing
  : >"${OUT}/${file}.tmp"
  for pass in 1 2 3 4; do
    "$@" 2>>"${LOGS}/snapshot_stderr.log" | strip_ansi >>"${OUT}/${file}.tmp"
    sort -u "${OUT}/${file}.tmp" | grep -v '^[[:space:]]*$' >"${OUT}/${file}"
    missing=0
    if [ "${file}" = nodes.txt ]; then
      for n in "${core_nodes[@]}"; do grep -qx "${n}" "${OUT}/${file}" || missing=1; done
    fi
    [ "${pass}" -ge 2 ] && [ "${missing}" = 0 ] && break
  done
  rm -f "${OUT}/${file}.tmp"
  say "  ${file}: $(wc -l <"${OUT}/${file}") lines (discovery passes: ${pass})"
}
snap_union nodes.txt ros2 node list --no-daemon --spin-time 5
snap_union topics.txt ros2 topic list -t --no-daemon --spin-time 5
snap controllers.txt ros2 control list_controllers
snap hardware_components.txt ros2 control list_hardware_components
snap hardware_interfaces.txt ros2 control list_hardware_interfaces
snap controller_params.yaml ros2 param dump /ackermann_steering_controller --no-daemon --spin-time 5
ros2 param get --no-daemon --spin-time 5 /robot_state_publisher robot_description 2>>"${LOGS}/snapshot_stderr.log" \
  | sed '1s/^String value is: //' >"${OUT}/robot_description_real.urdf"
say "  robot_description_real.urdf: $(wc -c <"${OUT}/robot_description_real.urdf") bytes"

# What the processes were really started with.
{
  for pat in ros2_control_node micro_ros_agent; do
    echo "## ${pat}"
    pgrep -a -f "lib/.*${pat}" | grep -v pgrep | cut -d' ' -f2- || echo "(not found)"
    echo
  done
} >"${OUT}/process_cmdlines.txt"
ctl_file="$(grep -o -- "--params-file [^ ]*mitt_vehicle[^ ]*\.yaml" "${OUT}/process_cmdlines.txt" \
  | head -1 | awk '{print $2}')"
if [ -n "${ctl_file}" ] && [ -f "${ctl_file}" ]; then
  cp "${ctl_file}" "${OUT}/controllers_file.yaml"
  say "  controllers_file.yaml <- ros2_control_node --params-file"
else
  say "  경고: ros2_control_node 명령줄에서 컨트롤러 파일을 못 찾음 (process_cmdlines.txt 확인)"
fi

# The Teensy answered: one message of each status topic.
{
  for t in /mitt/dbw/teensy_status /mitt/dbw/status; do
    echo "## ${t}"
    timeout 10 ros2 topic echo --once "${t}" 2>&1 || echo "(no message within 10 s)"
    echo
  done
} >"${OUT}/dbw_status.txt"
mode_line="$(grep -m1 "^mode:" "${OUT}/dbw_status.txt")"
say "  dbw_status.txt: Teensy ${mode_line:-응답 없음} (0 ESTOP, 1 MANUAL_RC, 2 AUTONOMOUS)"

# -- 4. Compare with the twin --------------------------------------------------------
cmp_rc=""
if [ -n "${SIM_DIR}" ]; then
  step "twin 기록과 비교 (${SIM_DIR#"${REPO}/"})"
  python3 "${TOOLS}" compare "${SIM_DIR}" "${OUT}" 2>&1 | tee "${LOGS}/compare.log"
  cmp_rc=${PIPESTATUS[0]}
else
  step "twin 기록이 없어 비교 건너뜀"
fi

# -- 5. Summary ----------------------------------------------------------------------
step "정리"
case "${cmp_rc}" in
  0) verdict="PASS" ;;
  1) verdict="FAIL" ;;
  2) verdict="REVIEW (이유를 모르는 한쪽 노드가 있음)" ;;
  *) verdict="비교 안 함" ;;
esac
{
  echo "# Gate 5 — 실차 쪽 기록 (${STAMP})"
  echo
  echo "- 실행: \`ros2_ws/bringup/launch_gate5_real.sh\` (커밋 $(git -C "${REPO}" rev-parse --short HEAD), 환경은 [env.txt](env.txt))"
  echo "- 실차: \`ros2 launch mitt_bringup real.launch.py vehicle:=${MITT_VEHICLE}\`$( [ "${CAMERA}" = 1 ] && echo ' + `aruco.launch.py`'), domain ${ROS_DOMAIN_ID}, 바퀴 띄움, 주행 없음"
  echo "- Teensy 응답: ${mode_line:-없음} ([dbw_status.txt](dbw_status.txt))"
  echo
  if [ -f "${OUT}/compare.md" ]; then
    cat "${OUT}/compare.md"
  else
    echo "twin 기록이 없어 비교하지 않음. twin 기록을 만든 뒤:"
    echo
    echo "\`\`\`bash"
    echo "ros2_ws/bringup/launch_gate5_sim.sh"
    echo "python3 ros2_ws/bringup/gate5_tools.py compare <..._sim 폴더> ${OUT#"${REPO}/"}"
    echo "\`\`\`"
  fi
  echo
  echo "## 실차의 컨트롤러"
  echo
  echo "\`\`\`"
  cat "${OUT}/controllers.txt"
  echo "\`\`\`"
} >"${OUT}/summary.md"
say "요약: ${OUT#"${REPO}/"}/summary.md"
say "  판정: ${verdict}"

if [ "${KEEP}" = 1 ]; then
  say "KEEP=1: 차 스택을 계속 띄워 둠. Ctrl-C로 정지"
  wait
fi
