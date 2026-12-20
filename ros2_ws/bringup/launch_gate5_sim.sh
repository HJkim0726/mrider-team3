#!/usr/bin/env bash
# Gate 5 (same launch, sim and hardware), the twin side, from one terminal.
#
#     ros2_ws/bringup/launch_gate5_sim.sh
#     GUI=1 ros2_ws/bringup/launch_gate5_sim.sh        # with the Gazebo window
#
# It starts the twin of vehicle 3 headless (sim.launch.py vehicle:=3), waits for
# both controllers, records what the twin runs, compares the URDF the twin loaded
# with the one real.launch.py would load (xacro sim:=false), drives the twin
# through the teleop chain, stops it, and leaves everything in one folder:
#
#   docs/build/evidence/vehicle3/gate5_launch_parity/<date-time>_sim/
#     summary.md                    결과 요약 (보고서·덱에 옮길 내용)
#     nodes.txt topics.txt controllers.txt hardware_components.txt
#     hardware_interfaces.txt       ros2 node/topic/control 출력
#     controller_params.yaml        twin이 실제로 쓰는 ackermann_steering_controller 파라미터
#     controllers_file.yaml         sim.launch.py가 쓴 컨트롤러 파일 (실차도 같은 함수로 만듦)
#     robot_description_sim.urdf    twin이 올린 URDF
#     robot_description_real.urdf   실차가 올릴 URDF (xacro sim:=false vehicle:=3)
#     urdf_compare.txt/.json        차이를 <hardware>, <gazebo>, 그 밖으로 나눈 결과
#     drive_check.json              F710 경로 주행 점검 (gate 1 headless teleop 항목도 됨)
#     env.txt                       git 커밋, 작업 트리 상태, ROS/Gazebo 버전
#     logs/                         sim, teleop 실행 로그
#
# Options (environment variables):
#     VEHICLE=3        which vehicle's twin. Default 3.
#     GUI=1            open the Gazebo window (default: headless, gz -s)
#     DRIVE_CHECK=0    skip the drive check
#     KEEP=1           leave the twin running at the end; Ctrl-C stops it
#     CONTROLLER_DELAY=15   sim.launch.py controller_delay (raise on a slow laptop)
#     GZ_ROS2_CONTROL_PREFIX=/path/install/gz_ros2_control
#                      where the Harmonic build of gz_ros2_control is, when it is
#                      not in this workspace (docs/design/software.md 6.2: there
#                      is no apt build of it for Humble + Harmonic). Default: this
#                      workspace, else ~/mrider/ros2_ws/install/gz_ros2_control.
#
# The twin runs where setup_env.sh puts it: ROS domain 0, loopback only
# (ROS_LOCALHOST_ONLY=1, GZ_IP=127.0.0.1). It never sees a vehicle, and a
# vehicle stack running in domain 13 at the same time is not disturbed.
#
# Vehicle side, later (with the car connected), the same items:
#     MITT_VEHICLE=3 source ros2_ws/setup_env.sh; export ROS_LOCALHOST_ONLY=0
#     ros2 launch mitt_bringup real.launch.py vehicle:=3
#     ros2 node list; ros2 control list_controllers; ros2 control list_hardware_interfaces

BRINGUP_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(dirname "${BRINGUP_DIR}")"
REPO="$(dirname "${WS}")"
VEHICLE="${VEHICLE:-3}"
GUI="${GUI:-0}"
DRIVE_CHECK="${DRIVE_CHECK:-1}"
KEEP="${KEEP:-0}"
CONTROLLER_DELAY="${CONTROLLER_DELAY:-15}"

# Twin environment: no vehicle domain. setup_env.sh is written for interactive
# shells and reads unset variables, so it is sourced before `set -u`.
unset MITT_VEHICLE ROS_DOMAIN_ID
# shellcheck source=../setup_env.sh
source "${WS}/setup_env.sh" >/dev/null
# gz_ros2_control: only that one package is laid over, so the mitt_* packages
# still come from this workspace.
GZRC_FROM="this workspace"
if ! ros2 pkg prefix gz_ros2_control >/dev/null 2>&1; then
  GZRC_FROM="not found"
  for cand in "${GZ_ROS2_CONTROL_PREFIX:-}" "${HOME}/mrider/ros2_ws/install/gz_ros2_control"; do
    if [ -n "${cand}" ] && [ -f "${cand}/share/gz_ros2_control/local_setup.bash" ]; then
      # shellcheck disable=SC1091
      source "${cand}/share/gz_ros2_control/local_setup.bash"
      GZRC_FROM="${cand}"
      break
    fi
  done
fi
set -uo pipefail

STAMP="$(date +%Y%m%d-%H%M%S)"
OUT="${REPO}/docs/build/evidence/vehicle${VEHICLE}/gate5_launch_parity/${STAMP}_sim"
LOGS="${OUT}/logs"
TOOLS="${BRINGUP_DIR}/gate5_tools.py"
STEP=0
STEPS=6

say()  { echo "[gate5-sim] $*"; }
# ros2 control prints the state in color.
strip_ansi() { sed 's/\x1b\[[0-9;]*m//g'; }
step() { STEP=$((STEP + 1)); echo; echo "[gate5-sim] ${STEP}/${STEPS} $*"; }

# -- 1. Preflight ---------------------------------------------------------------
step "사전 점검"
problems=()
for pkg in mitt_bringup mitt_description mitt_control mitt_sim ros_gz_sim ros_gz_bridge \
           gz_ros2_control controller_manager twist_mux teleop_twist_joy; do
  ros2 pkg prefix "${pkg}" >/dev/null 2>&1 || problems+=("package ${pkg} not found (colcon build --symlink-install, or apt)")
done
[ "${GZRC_FROM}" = "not found" ] && problems+=("gz_ros2_control (Harmonic build) not found: GZ_ROS2_CONTROL_PREFIX=/path/install/gz_ros2_control, or build it as docs/design/software.md 6.2 says")
command -v xacro >/dev/null || problems+=("xacro not installed: sudo apt install ros-humble-xacro")
if pgrep -f "gz sim" >/dev/null 2>&1; then
  problems+=("another Gazebo is already running (pgrep -af 'gz sim'). Stop it first: two twins in domain 0 see each other")
fi
if [ ${#problems[@]} -gt 0 ]; then
  say "시작하지 않음:"
  for p in "${problems[@]}"; do say "  - ${p}"; done
  exit 1
fi
mkdir -p "${LOGS}"
say "증거 폴더: ${OUT#"${REPO}/"}"
say "gz_ros2_control: ${GZRC_FROM}"
say "twin 환경: ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-unset(0)}, ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY}, GZ_IP=${GZ_IP}"
# A daemon started from a shell with other settings sees nothing of this graph.
ros2 daemon stop >/dev/null 2>&1

{
  echo "date: $(date '+%Y-%m-%d %H:%M:%S %z')"
  echo "git commit: $(git -C "${REPO}" rev-parse --short HEAD) ($(git -C "${REPO}" rev-parse --abbrev-ref HEAD))"
  echo "git working tree:"
  git -C "${REPO}" status --short | sed 's/^/  /'
  echo "ROS_DISTRO=${ROS_DISTRO:-?} RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-?}"
  echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-unset} ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY} GZ_IP=${GZ_IP}"
  echo "gazebo: $(gz sim --version 2>/dev/null | head -1)"
  echo "gz_ros2_control: $(grep -m1 -o '<version>[^<]*' "$(ros2 pkg prefix gz_ros2_control 2>/dev/null)/share/gz_ros2_control/package.xml" 2>/dev/null | sed 's/<version>//') from ${GZRC_FROM}"
  echo "launch: ros2 launch mitt_bringup sim.launch.py vehicle:=${VEHICLE} gz_args:=$( [ "${GUI}" = 1 ] && echo '-r' || echo '-r -s') controller_delay:=${CONTROLLER_DELAY}"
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
  say "twin 정지 중..."
  for pid in "${pids[@]}"; do kill -INT -- "-${pid}" 2>/dev/null; done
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

# -- 2. Twin up -----------------------------------------------------------------
step "twin 시작 ($( [ "${GUI}" = 1 ] && echo 'Gazebo 창 포함' || echo '헤드리스'), vehicle:=${VEHICLE})"
gz_args="-r -s"; [ "${GUI}" = 1 ] && gz_args="-r"
start sim ros2 launch mitt_bringup sim.launch.py "vehicle:=${VEHICLE}" "gz_args:=${gz_args}" \
  "controller_delay:=${CONTROLLER_DELAY}"
say "  joint_state_broadcaster, ackermann_steering_controller가 active 될 때까지 대기 (최대 240초)"
ready=0
t_start=${SECONDS}
next_note=30
while [ $((SECONDS - t_start)) -lt 240 ]; do
  alive_or_die
  ctl="$(ros2 control list_controllers 2>/dev/null | strip_ansi)"
  # "] active" and not "inactive"
  if grep -Eq "^ackermann_steering_controller.*[[:space:]]active([[:space:]]|$)" <<<"${ctl}" && \
     grep -Eq "^joint_state_broadcaster.*[[:space:]]active([[:space:]]|$)" <<<"${ctl}"; then
    ready=1; break
  fi
  if [ $((SECONDS - t_start)) -ge ${next_note} ]; then
    say "  ... $((SECONDS - t_start))초"; next_note=$((next_note + 30))
  fi
  sleep 2
done
if [ "${ready}" != 1 ]; then
  say "컨트롤러가 active 되지 않음. sim 로그 끝부분:"
  tail -n 25 "${LOGS}/sim.log"
  say "느린 노트북이면 CONTROLLER_DELAY=30으로 다시"
  exit 1
fi
say "  컨트롤러 active"

# -- 3. Snapshot ----------------------------------------------------------------
step "twin이 실제로 띄운 것 기록"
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
  | sed '1s/^String value is: //' >"${OUT}/robot_description_sim.urdf"
say "  robot_description_sim.urdf: $(wc -c <"${OUT}/robot_description_sim.urdf") bytes"
ctl_file="$(grep -o "controller parameters from [^ ]*" "${LOGS}/sim.log" | head -1 | awk '{print $4}')"
if [ -n "${ctl_file}" ] && [ -f "${ctl_file}" ]; then
  cp "${ctl_file}" "${OUT}/controllers_file.yaml"
  say "  controllers_file.yaml <- ${ctl_file}"
fi

# -- 4. URDF: twin vs vehicle ---------------------------------------------------
step "URDF 비교: twin이 올린 것 vs 실차가 올릴 것 (xacro sim:=false vehicle:=${VEHICLE})"
xacro "$(ros2 pkg prefix mitt_description)/share/mitt_description/urdf/mitt.urdf.xacro" \
  sim:=false "vehicle:=${VEHICLE}" >"${OUT}/robot_description_real.urdf" 2>"${LOGS}/xacro_real.log"
urdf_line="$(python3 "${TOOLS}" urdf-compare "${OUT}/robot_description_sim.urdf" \
  "${OUT}/robot_description_real.urdf" "${OUT}")"
urdf_rc=$?
say "  ${urdf_line}"
[ "${urdf_rc}" = 0 ] && say "  -> 플러그인(<hardware>)과 <gazebo> 말고는 같음" \
                     || say "  -> 그 밖에도 다른 곳 있음: urdf_compare.txt의 'ANYWHERE ELSE'"

# -- 5. Drive the twin through the teleop chain ----------------------------------
drive_rc=""
if [ "${DRIVE_CHECK}" = 1 ]; then
  step "주행 점검: 가짜 F710 /joy -> teleop_twist_joy -> twist_mux -> 컨트롤러 -> odometry"
  # joy_dev:=99 keeps joy_node off a real F710 that may be plugged into this laptop.
  start teleop ros2 launch mitt_control teleop.launch.py use_sim_time:=true joy_dev:=99
  for _ in $(seq 20); do
    ros2 topic list --no-daemon 2>/dev/null | grep -qx /cmd_vel_joy && break
    sleep 1
  done
  python3 "${TOOLS}" drive-check "${OUT}/drive_check.json" 2>&1 | tee "${LOGS}/drive_check.log"
  drive_rc=${PIPESTATUS[0]}
else
  step "주행 점검 건너뜀 (DRIVE_CHECK=0)"
fi

# -- 6. Summary -----------------------------------------------------------------
step "정리"
nodes="$(sed 's/^/    /' "${OUT}/nodes.txt")"
controllers="$(sed 's/^/    /' "${OUT}/controllers.txt")"
hw="$(sed 's/^/    /' "${OUT}/hardware_components.txt")"
verdict_urdf="$( [ "${urdf_rc}" = 0 ] && echo '같음 (`<hardware>` 플러그인과 `<gazebo>`만 다름)' || echo '다른 곳 있음 — urdf_compare.txt 확인')"
case "${drive_rc}" in
  0) verdict_drive="통과" ;;
  "") verdict_drive="실행 안 함" ;;
  *) verdict_drive="실패 — drive_check.json 확인" ;;
esac
cat >"${OUT}/summary.md" <<EOF
# Gate 5 — twin 쪽 기록 (${STAMP})

- 실행: \`ros2_ws/bringup/launch_gate5_sim.sh\` (커밋 $(git -C "${REPO}" rev-parse --short HEAD), 환경은 [env.txt](env.txt))
- twin: \`ros2 launch mitt_bringup sim.launch.py vehicle:=${VEHICLE} gz_args:="${gz_args}"\`, domain 0, loopback

## 결과

| 항목 | 결과 | 근거 파일 |
|---|---|---|
| URDF: twin이 올린 것 vs 실차 xacro (\`sim:=false\`) | ${verdict_urdf} | [urdf_compare.txt](urdf_compare.txt) |
| 컨트롤러 파라미터 | twin은 sim.launch.py가 \`vehicle_config.controllers_for\`로 만든 파일을 씀 (복사본 controllers_file.yaml). real.launch.py도 같은 함수로 같은 파일을 만듦 | [controllers_file.yaml](controllers_file.yaml), [controller_params.yaml](controller_params.yaml) |
| F710 경로 주행 (deadman, 전진, 조향, 정지) | ${verdict_drive} | [drive_check.json](drive_check.json) |

### twin의 컨트롤러

\`\`\`
${controllers}
\`\`\`

### twin의 하드웨어 컴포넌트

\`\`\`
${hw}
\`\`\`

### twin의 노드

\`\`\`
${nodes}
\`\`\`

## 남은 것: 실차 쪽

차를 연결하고 같은 항목을 찍어 이 폴더 옆에 \`<date-time>_real/\`로 둔 뒤 비교:

\`\`\`bash
MITT_VEHICLE=3 source ros2_ws/setup_env.sh; export ROS_LOCALHOST_ONLY=0
ros2 launch mitt_bringup real.launch.py vehicle:=3
ros2 node list; ros2 control list_controllers
ros2 control list_hardware_components; ros2 control list_hardware_interfaces
\`\`\`

기대: 컨트롤러 이름·타입·상태와 인터페이스는 같고, 하드웨어 컴포넌트의 플러그인만
\`gz_ros2_control/GazeboSimSystem\` -> \`mitt_hardware/MittSystem\`으로 바뀜.
실차에만 있는 노드(micro_ros_agent, marker_steering, rplidar, scan_range_fix)는 플러그인
아래쪽이라는 설명이 필요함. 특히 marker_steering은 "한쪽에만 노드를 추가하지 말라"
(\`real.launch.py\` docstring)와 부딪히는지 질문이 나올 수 있음: vehicle 3 펌웨어가 각도 대신
effort를 받아서 Teensy의 각도 루프를 노트북으로 옮긴 것이고, 하드웨어 플러그인 아래 층이라
twin에는 필요 없음.

## 보고서 행 (초안, 실차 쪽 기록 후 완성)

| Gate | Target | Measured | Trials | Procedure and conditions | Raw data |
|---|---|---|---|---|---|
| Same launch, sim and hardware | plugin only | Twin: URDF ${urdf_line_short:-see urdf_compare.txt}; vehicle side pending | 1 snapshot (twin) | sim.launch.py vehicle:=${VEHICLE} headless vs xacro sim:=false, same commit | \`docs/build/evidence/vehicle${VEHICLE}/gate5_launch_parity/${STAMP}_sim/\` |
EOF
# One-line URDF result for the report row.
if [ "${urdf_rc}" = 0 ]; then
  sed -i "s|Twin: URDF see urdf_compare.txt|Twin: URDF differs only in the ros2_control hardware plugin and \\\`<gazebo>\\\`|" "${OUT}/summary.md"
else
  sed -i "s|Twin: URDF see urdf_compare.txt|Twin: URDF differs outside the plugin (urdf_compare.txt)|" "${OUT}/summary.md"
fi
say "요약: ${OUT#"${REPO}/"}/summary.md"
say "  URDF: ${verdict_urdf//\`/}"
say "  주행 점검: ${verdict_drive}"

if [ "${KEEP}" = 1 ]; then
  say "KEEP=1: twin을 계속 띄워 둠. Ctrl-C로 정지 (이 터미널: ROS_DOMAIN_ID unset, ROS_LOCALHOST_ONLY=1)"
  wait
fi
