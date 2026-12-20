# mrider-team3 남은 게이트 정리 (vehicle 3)

기준: 저장소 HEAD `a58d17f`, 최종발표 덱 현재 상태. 저장소 확인은 desk-ubuntu-agent가 읽기만 해서 했음.

## 0. 먼저 알아 둘 것

- **게이트 결과는 세 곳에 다 들어가야 함**
  - 최종발표 Results (4분): 게이트마다 숫자, 절차, 조건, 시행 횟수
  - 최종 보고서 `docs/course/reports/vehicle3.md` 3절 Results: 게이트당 한 줄 (Target / Measured / Trials / Procedure and conditions / Raw data). 12/21 수업 전 fork에 커밋
  - `docs/build/` 기록 시트: Team deliverable "Acceptance evidence" 25점이 여기서 채점됨
- **못 잰 게이트도 빈칸이면 안 됨.** "Not measured, because …"와 이유를 적음. 목표 미달은 실제로 나온 숫자를 그대로 적음.
- **게이트 수치를 내는 측정 코드(`mitt_bench`)는 저장소에 없음.** 대부분 `ros2 topic hz`, `ros2 bag record`로 기록한 뒤 bag을 분석해야 함. 12/20 SLAM·Nav2 분석 스크립트(`materials/slam_nav2/scripts/`)는 다시 쓸 수 있음.
- **증거 파일이 git에 안 들어가 있음.** `bags/`, `runs/`, `misc/`, `docs/course/reports/vehicle3.md`는 git 밖(`??`)이라, fork에 넣어야 심사에서 근거로 쓸 수 있음.
- `final-report.md` 표에는 조향 폐루프, override 두 층, 차체 V1–V3 행이 없음. 보고서에 따로 행을 추가해야 함.

## 1. 한눈에 보기

| # | 게이트 | 목표 | 지금 상태 | 남은 일 | 측정 코드 |
|---|---|---|---|---|---|
| 1 | colcon build/test | 깨끗함, 린터 아닌 테스트, twin teleop headless 점검 | 기능 테스트 통과, 린터 125개 중 62개 실패 | headless teleop 점검, 린터 실패 설명 | CI 있음, headless 점검은 없음 |
| 2 | /mitt/dbw/status 주기 | ≥ 50 Hz | 12/20 bag 평균 57.9–60.0 Hz (참고값) | 정식 측정, 두 토픽 모두 | 없음 (`ros2 topic hz`) |
| 3 | USB 세션 끊김 | 30분 이상 0회 | 측정 안 함. 12/20 Nav2 bag에서 0.25 s 넘는 끊김 8번 | 30분 연속 기록 | 없음 |
| 4 | F710 → 바퀴 지연 | p95 ≤ 100 ms | 측정 안 함 | 토픽 녹화 후 분석 | 없음 |
| 5 | sim과 실차 같은 launch | 플러그인만 다름 | sim 쪽만 확인 | 실차에서 실행, 차이 확인 | 실행 명령 있음, 판정 코드 없음 |
| 6 | twin 대 실차 | 10% 이내 | 휠베이스 0%, 안쪽 +9%, 바깥 +12%, 반경 −20% | 실차 조향 속도·명령 지연, 반경·바깥 조향 재실측 | twin 쪽만 있음 |
| 7 | odometry 20 m 직선 | drift ≤ 2% | 측정 안 함 | 20 m 주행 3–5회 | 없음 |
| 8 | 20 m 8자 heading | ≤ 5° | 측정 안 함 | 8자 주행 3–5회 | 없음 |
| 9 | SLAM 루프 | ≥ 30 m 루프, 같은 벽 ≤ 10 cm, Nav2에 수정 없이 로드 | 12/20: 46.8 m 왕복, 같은 벽 1–18 cm 미달, Nav2 로드 확인 불가 | 진짜 30 m 루프 재매핑, 지도 저장·로드 증거 | 실행 명령 있음, 분석은 12/20 스크립트 |
| HW | 조향 폐루프 | 정상상태 ≤ 1.0°, RMS ≤ 1.5°, 10° step ≤ 400 ms, overshoot ≤ 15% | 기록 없음 | sweep·step 시험 | 지표 계산 코드 없음 |
| HW | override 두 층 | RC가 언제든 되찾음, Teensy 멈춰도 MUX 동작 | 펌웨어 논리 테스트만 CI 통과 | 실차 시연 영상 | 벤치 스케치만 |
| HW | bring-up Stage 0–5 | 순서대로 통과 | 체크리스트 모두 ☐ | 단계별 증거 정리 | 없음 |
| HW | 차체 V1–V3 | stall 전류, 센서축 회전량, 축 지름 | 모두 빈칸 | 멀티미터, 각도기, 캘리퍼스로 측정 | V2 일부만 |

## 2. 다시 녹화할 때 bag 하나로 대부분 커버하는 명령

12/20 bag에는 `/joy`, `/mitt/dbw/command`, Nav2 액션 상태, BT 로그, `/initialpose`, 카메라 영상이 없어서 일부 게이트를 판정할 수 없었음. 아래 토픽을 같이 녹화하는 것을 추천.

```bash
ros2 bag record --include-hidden-topics -o <이름> \
  /mitt/dbw/status /mitt/dbw/teensy_status /mitt/dbw/command /mitt/dbw/effort_command \
  /joy /cmd_vel_joy /cmd_vel \
  /tf /tf_static /scan /map /imu/data \
  /odometry/filtered /ackermann_steering_controller/odometry \
  /aruco/pose \
  /initialpose /amcl_pose /goal_pose /plan \
  /navigate_to_pose/_action/status /behavior_tree_log
```

- `--include-hidden-topics`는 `_action/status`를 녹화하려면 필요함.
- 시연 영상용으로 휴대폰 영상도 같이 찍어 두면 Demo Video 슬라이드에 씀.

## 3. 게이트별 상세

### 1. colcon build/test
- **돌릴 것**: CI `.github/workflows/workspace.yml:211-219`
  ```bash
  colcon build
  colcon test --packages-select mitt_description mitt_hardware --ctest-args -R '^functional_'
  colcon test-result --verbose
  ```
  펌웨어 `control_test`, `cal_math_test`도 CI에서 돎.
- **없는 것**: twin teleop headless 점검 코드. 가장 가까운 것은 `misc/twin_docker/merge3/cmd_probe.py`(git 밖, 통과/실패 판정 없음). headless 인자는 `gz_args:="-r -s"`.
- `test_marker_steering_core.py`는 `functional_` 접두사가 없어서 CI에서 안 돎.
- **채울 곳**: `final-report.md:84`, `05-software.md:290`

### 2. /mitt/dbw/status ≥ 50 Hz
- **돌릴 것**: `ros2 topic hz /mitt/dbw/status` 와 `ros2 topic hz /mitt/dbw/teensy_status`
  - vehicle 3은 Teensy가 `/mitt/dbw/teensy_status`로 내보내고, `marker_steering.py`가 그것을 `/mitt/dbw/status`로 다시 내보냄. 그래서 두 토픽을 모두 재야 함.
- 필요한 것: Teensy USB 연결, `micro_ros_agent`, `MITT_VEHICLE=3`
- 평균만이 아니라 최소 주기와 끊김도 적을 것 (bag의 메시지 간격 분포)
- **채울 곳**: `05-software.md:281`, `final-report.md:86`

### 3. USB 세션 30분 끊김 0회
- **돌릴 것** (`04-firmware.md:323-328`):
  ```bash
  ros2 topic hz /mitt/dbw/status > /tmp/dbw_hz.log 2>&1 &
  sleep 1800 && kill %1
  ```
  30분 이상 bag을 같이 녹화하면 메시지 간격으로 끊김을 셀 수 있음.
- 대신 쓸 수 있는 것: `mitt_hardware/src/mitt_system.cpp:304-314`의 "is stale (> 250 ms)"와 "resumed" 로그 줄 수
- 주의: 12/20 Nav2 bag에서 0.9–14 s 끊김이 여러 번 있었음 (Teensy 재시작이나 USB 재연결로 보임). 케이블·포트 점검 후 측정 권장
- **채울 곳**: `final-report.md:87`, `05-software.md:292`, `04-firmware.md:346`

### 4. F710 → 바퀴 지연 p95 ≤ 100 ms
- **코드 없음.** bag 분석 스크립트를 새로 써야 함.
- **돌릴 것**: 바퀴 띄운 상태에서 teleop
  ```bash
  ros2 launch mitt_control teleop.launch.py use_sim_time:=false
  ```
  `/joy`, `/cmd_vel_joy`, `/mitt/dbw/command`(vehicle 3은 `/mitt/dbw/effort_command`도), `/mitt/dbw/status`를 녹화하고, 스틱 입력 시각 → 바퀴 엔코더(drive_ticks)나 조향각이 처음 변하는 시각의 차이를 여러 번 재서 p95를 냄.
- 다른 방법: 고속 카메라로 패드와 바퀴를 한 화면에 찍기
- **채울 곳**: `final-report.md:88`, `06-bench-test.md:364`

### 5. sim과 실차 같은 launch (ADR-SW4)
- **돌릴 것**
  ```bash
  # 실차
  MITT_VEHICLE=3 source ros2_ws/setup_env.sh
  ros2 launch mitt_bringup real.launch.py vehicle:=3
  # sim
  ros2 launch mitt_bringup sim.launch.py vehicle:=3
  # 양쪽에서
  ros2 control list_controllers
  ros2 control list_hardware_components
  # 증거 묶음 (git 밖 스크립트)
  bash misc/twin_docker/merge3/m3.sh snapshot <dir>
  ```
- 기존 sim 쪽 결과: URDF 차이는 `<hardware>`와 `<gazebo>` 블록뿐 (17cbb11 이전 시점)
- 질문 대비: `marker_steering` 노드가 실차 쪽에만 있음 (17cbb11). "한쪽에만 노드를 추가하지 말라"는 규칙(`real.launch.py:35-38`)과 맞는지 설명이 필요함.
- **채울 곳**: `final-report.md:89`

### 6. twin 대 실차 10%
- **twin 쪽** (git 밖): `misc/twin_docker/merge2_sim_measure.py` → `metrics.json`. 기존 값: 휠베이스 0.535 m, 조향 한계 20°, 조향 속도 1.0 rad/s, 명령 지연 0.018 s
- **실차 쪽 남은 것**
  - 조향 속도 한계, 명령 지연: 코드 없음. 조향 step 명령을 주고 `/mitt/dbw/command`와 `/mitt/dbw/status`(steering_angle, steering_setpoint, stamp)를 녹화해서 기울기와 지연을 계산
  - 바깥 바퀴 조향과 최소 회전 반경 재실측 (반경 1.955 m는 임시값)
- 주의: `marker_steering.yaml:25` `max_angle 0.30`(17.2°)은 twin 20°보다 14% 작음
- **채울 곳**: `final-report.md:90`, `02-mechanical.md:333-344`, `06-bench-test.md:156-157`

### 7. odometry 20 m 직선 drift ≤ 2%
- **코드 없음.** EKF만 돌리고 bag으로 계산
  ```bash
  ros2 launch mitt_localization ekf.launch.py
  ```
- 절차: 줄자로 20 m 표시 → 직선 주행 → `/odometry/filtered` 이동 거리와 줄자 거리 비교 → 3–5회, 속도·바닥·배터리 전압 기록
- 녹화: `/ackermann_steering_controller/odometry`, `/odometry/filtered`, `/imu/data`, `/mitt/dbw/status`
- **채울 곳**: `07-manual-drive.md:140`, `06-bench-test.md:238-246`, `final-report.md:91`

### 8. 20 m 8자 뒤 heading ≤ 5°
- **코드 없음.** docs/build/에 절차도 기록 칸도 없음 (`calibration.md:194-196` 한 줄뿐)
- 절차: 바닥에 출발 방향 기준선 → 닫힌 20 m 8자 → 출발점에 같은 방향으로 정렬 → EKF yaw 시작·끝 차이 → 3–5회
- 녹화: `/imu/data`, `/odometry/filtered`, `/tf`
- **채울 곳**: `final-report.md:92` (docs/build/에는 행을 새로 만들어야 함)

### 9. SLAM 루프
- **돌릴 것** (`08-autonomous.md`)
  ```bash
  MITT_VEHICLE=3 source ros2_ws/setup_env.sh
  ros2 launch mitt_bringup real.launch.py vehicle:=3
  ros2 launch mitt_navigation slam.launch.py use_sim_time:=false
  # 지도 저장
  ros2 run nav2_map_server map_saver_cli -f config/maps/test_course
  # 저장한 지도로 위치 추정 (절대경로 필수)
  ros2 launch mitt_navigation localization.launch.py use_sim_time:=false map:=/absolute/path/to/test_course.yaml
  ros2 launch mitt_navigation nav2.launch.py vehicle:=3 use_sim_time:=false
  ```
- 12/20 결과의 약점과 다시 할 것
  - 같은 복도 왕복이라 진짜 30 m 루프가 아님 → 다른 길로 돌아오는 30 m 이상 루프 경로로 매핑
  - 같은 벽 1–18 cm로 미달 → 출발·끝에서 정지 스캔을 몇 초씩 남기면 12/20과 같은 방법으로 비교 가능
  - Nav2 로드 증거 없음 → 저장한 지도 파일(yaml, pgm)과 로드한 RViz 화면 캡처를 남김
- 분석: 12/20 스크립트 재사용 (`materials/slam_nav2/scripts/`)
- **채울 곳**: `08-autonomous.md:81-90`(30 m, 같은 벽, Nav2 로드 행은 새로 추가), `final-report.md:93`

### Nav2 goal (게이트는 아니지만 Merge 4 3단계와 시연 항목)
- 12/20: 목표 5개 모두 0.6 m 안에 못 들어감. 가장 가까이 간 것이 1.16 m
- 다시 할 때 녹화: `/goal_pose`, `/navigate_to_pose/_action/status`, `/behavior_tree_log`, `/initialpose`, `/amcl_pose`, `/plan`, `/cmd_vel`, `/mitt/dbw/status`
- 초기 위치(2D Pose Estimate)를 정확히 주고, USB 끊김부터 해결해야 함

### HW. 조향 폐루프
- **지표 계산 코드 없음.** 루프는 `marker_steering.py`(ArUco 각도로 노트북에서 PID, `real.launch.py vehicle:=3`이 자동 실행)
  ```bash
  ros2 launch mitt_perception aruco.launch.py
  ros2 param set /marker_steering kp 1.5   # 게인 조정
  ```
- 절차 (`04-firmware.md:404-408`): ±20°에서 여러 각도 명령, 느린 삼각 sweep으로 RMS, 10° step으로 90% 도달 시간과 overshoot
- 설계 제약: 루프 50 Hz(문서는 200 Hz 로깅 요구), deadband 1°, kp 튜닝 전
- 녹화: `/mitt/dbw/status`, `/mitt/dbw/teensy_status`, `/mitt/dbw/effort_command`, `/aruco/pose`
- **채울 곳**: docs/build/와 final-report 모두 칸이 없음 → 새로 추가

### HW. override 두 층
- CI에서 도는 펌웨어 논리 테스트: `control_test.cpp:115`(스틱 움직이면 수동 전환), `:142`(MUX 전환 시 ESTOP, RC loss)
- 실차 시연이 필요함: gamepad로 주행 중 RC가 되찾기(Layer A), Teensy를 멈춘 상태에서 MUX로 되찾기(Layer B), E-stop이 traction을 끊고 STOCK으로 돌아감. ≤ 200 ms 확인용 영상
- 벤치 스케치: `cd firmware/bench && pio run -e dbw_relay_test -t upload -t monitor` (`kbd_drive`, `ibus_check`도 있음)
- **채울 곳**: `06-bench-test.md:102-104`, `07-manual-drive.md:259-262`, `04-firmware.md:482-483`

### HW. bring-up Stage 0–5
- 통합 스크립트 없음. 체크리스트: Stage 0 `04-firmware.md:341-347`, Stage 1 `:434-440`, Stage 2 `:479-485`, Stage 3·4 `06-bench-test.md:136-152`, Stage 5 `07-manual-drive.md:297-305`
- `final-demo.md:137`: Stage 5를 통과하지 않으면 바닥 주행 불가 (시연 hard gate)
- Stage 1 결과를 적을 `docs/build/validation-report.md`는 아직 없음

### HW. 차체 V1–V3
- V1 조향 모터 stall 전류: 멀티미터, `I_stall ≈ 12 V / R` (`order-log.md:486-502`)
- V2 센서축 회전량: 각도기. `pio run -e calibrate_vehicle -t upload -t monitor`가 AS5600 counts만 일부 확인
- V3 축 지름: 캘리퍼스
- **채울 곳**: `order-log.md:482-483, 577-585, 591-592`, `02-mechanical.md:380-387`

## 4. 덱에서 채울 자리

- Results by Gate 표 (번호 1–9 행)
- Gate 2, 3, 4, 5, 7, 8 슬라이드: 지금 "해야 함" 상태
- Gate 9 (1/2)(2/2), Nav2 Goals (1/2)(2/2): 새 데이터로 교체 예정
- Required Gates 표의 O/X 열
- Demo Video & Map: 시연 영상 자리 비어 있음
