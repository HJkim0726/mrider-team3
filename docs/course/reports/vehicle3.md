# Vehicle 3 — Final Report

| | |
|---|---|
| Team | MRider 3팀 |
| Members and tracks | 황욱조 — E; 이환수 — E/C; 류승지 — E; 이용수 — E; 김현준 — E/C/S; W — 전원 공동 수행 (실제 수행 역할 기준) |
| Fork | [https://github.com/HJkim0726/mrider-team3](https://github.com/HJkim0726/mrider-team3) |
| Fork commit this report describes | `19da4bc96582aff529afd01e36fd2994be820e6c` |
| Firmware commit on the vehicle | 12/19 IMU 시험: `4fa789c` + 미커밋 작업 트리. 최종 차량 업로드 커밋은 미확인 |
| Bring-up stage passed | 연속 통과한 최종 Stage 및 날짜 미확인. Stage 5 승인 증거 없음 |

> 작성 기준: 보고서 기준 팀 스냅샷 `19da4bc`, 교수님 레포 `3ac0717`, 팀의 기존 실험 기록 및 최신 발표 자료(2026-12-21, 63장). PPT의 12/20 오프라인 분석 수치는 팀 발표 기록으로 인용하며 원본 bag 및 분석 스크립트가 없어 독립 재검증하지 못했다. 코드 설정, 팀의 실험 보고, 원본 증거를 구분한다. 12/20 실험 요약은 이전 커밋 `a58d17f` 기준의 [remaining_gates.md](../remaining_gates.md)에서 인용하며 최신 코드로 동일 결과를 재현했다는 의미는 아니다. 12/21 G5 및 headless teleop 시험은 별도 커밋 `9d044a7` (gate-bringup, 미추적 파일 존재)의 실행 증거이며, 최종 차량 펌웨어 업로드 커밋과 동일하다고 가정하지 않는다.

## 1. Approach

[공식 software.md §8](../../design/software.md#8-semester-1-scope-and-software-acceptance-gates)의 필수 목표는 신뢰 가능한 DBW, 작동하는 Twin, 실내 SLAM 지도이며 Nav2 goal-seeking은 stretch goal이다. 목표는 순정 전동 차량을 연구·교육용 Drive-by-Wire(DBW) 플랫폼으로 개조하고, 실측 기반 Digital Twin과 ROS 2 제어 인터페이스를 연결하여 수동 주행, 위치 추정, 지도 작성 및 자율주행을 단계적으로 검증하는 것이었다. 사람의 제어권 회수와 비상정지를 자율주행보다 우선한다.

| Track | 초기 목표 | 실제 진행 및 변경 |
|---|---|---|
| E — Electrical & Firmware | Teensy 4.1, micro-ROS, MDDS30, 센서, 릴레이 및 RC override | 전장 구성 및 펌웨어 구현. AS5600 신뢰성 문제로 조향 PID를 호스트로 이전 |
| C — Chassis & Measurement | 차체 실측, 센서 장착, 좌표계 정의 | 실측 YAML 및 센서 마운트 반영. 마스트 대신 보닛 LiDAR와 후방 D455 사용 |
| S — Simulation & Validation | 실측 기반 Gazebo Twin, 기능 테스트, 실차 비교 | 치수 및 기능 테스트, 회전 주행 비교 수행. 실제 시험 공간 world 및 전체 비교 미완료 |
| W — Software & Autonomy | ros2_control 실차 인터페이스, teleop, odometry, SLAM, Nav2 | 기존 상위 인터페이스 유지, 카메라 조향 노드와 LiDAR 보정 통합. 실차 SLAM 지도 저장 및 Nav2 목표 시험까지 수행했으나 정량 기준 미충족 |

AS5600의 반복적인 자기장 이상과 비단조 RAW 출력 때문에 기존 MCU 내부 조향 폐루프를 완료하지 못했다. 이에 D455와 ArUco를 이용하는 외부 조향 제어로 변경했다. 전장 및 센서 기능, Twin 검증 이후 실차 SLAM과 Nav2 시험까지 진행했다. 12/20 목표점 시험 5회는 모두 실패했다. 12/21에는 시뮬레이션과 정지 실차의 상위 제어 인터페이스 일치를 확인했다(G5 팀 판정 PASS). 실차 폐루프 조향의 정량 성능은 미검증이며 SLAM 기준과 추가 목표인 Nav2 목표 도달은 미달하였다. 기존 MCU 조향 방식은 포기하고 카메라 피드백으로 전환했으며, 실제 복도 world 및 전체 동적 검증은 완료하지 못했다.

## 2. Implementation

### Electrical & Firmware

| 실제 기여 | 담당 |
|---|---|
| Teensy DBW 회로 구성, 센서 구동 펌웨어 | 황욱조 |
| 모터 제어 회로 구성 | 이환수 |
| 센서 회로 구성 | 이환수, 류승지, 이용수 |
| E-stop 릴레이 회로 구성 | 류승지, 이용수 |
| 센서 납땜 | 이환수, 류승지 |
| Camera/LiDAR 드라이버 | 김현준 |

Teensy 4.1의 5 ms(200 Hz) 설정 루프와 micro-ROS를 이용해 명령 및 상태를 처리한다. MDDS30의 두 채널은 조향 모터와 후륜 구동 모터를 제어한다. Pololu #2806 신호 MUX와 K1–K4 릴레이를 사용하며, 코일 OFF 시 순정 ECU에 모터가 연결된다. CH5는 RC 신호 직접 선택 경로를 제공한다. K0는 E-stop으로 트랙션 전원을 차단하며, 순정 ECU 복귀와 전원 차단은 별개 동작이다. 로직 팩(12.8 V LiFePO₄)과 트랙션 팩(12 V)을 분리하고 공식 전장 설계는 트랙션 25 A 및 로직 5 A 퓨즈와 MDDS30 B− 스타 접지를 규정한다. 실제 분기별 퓨즈 정격 및 조향 AWG20 배선의 별도 과전류 보호 설치 여부는 확인되지 않았다.

- AS5600: I²C 0x36, 12-bit 절대각. 기존 설계이며 최신 조향 피드백에서는 대체됨.
- DRV5013 두 개: 후륜 자석 18개, 설계상 36 counts/rev. 전진 카운트 감소에 맞춰 방향 반전.
- BNO085: Wire1, `/imu/data` 발행. 12/19 반시계 회전에서 yaw와 gyro z가 증가하여 REP-103의 회전 부호와 일치했다. 전체 축 및 절대 정확도 검증은 미완료이다.
- 5 m 수동 rollout 유효 측정 2회에서 각각 −279 counts. 거리 환산 계수 `5/279 = 0.017921 m/count` (무부하 반지름과 36 counts/rev로 계산한 0.017017 m/count보다 약 5.3% 큼)를 `vehicle_config.hpp`에 반영. 독립적인 거리·속도 정확도 검증은 아님.

최신 vehicle3 설정은 `angleAlwaysOk=true`, `effortCommand=true`, 조향 polarity −1, 구동 polarity +1, 속도 제한 0.6 m/s이다. MCU의 AS5600 기반 판단을 우회하므로 호스트 피드백과 timeout에 의존하는 부분이 증가했다. `receiverFailsafeVerified=true` 설정 자체는 실제 안전 시험의 증거가 아니다. 기존 릴레이 전환 및 E-stop 시연은 PPT 9, 11, 47p에 기록되어 있다. 최신 펌웨어의 마커 손실·명령 손실·RC 회수·안전 정지에 대한 전체 실차 검증 기록은 없다.

보정 도구는 수동/자동 조향 보정, 반복 RAW 검사, EEPROM 저장 및 host 설정 반영 스크립트를 포함한다. `readCalibrationStorage()`는 EEPROM 레코드의 차량 번호와 유효성을 검사하고 조향 계수를 계산하지만 version 1의 `actuationApproved`는 항상 false이다. 따라서 저장 성공이나 가상 자동 보정 테스트 성공은 실차 구동 승인과 다르다. 최신 effort 모드에서는 MCU 자체의 각도 기반 stall/limit 보호가 우회되며 MANUAL 경로는 RC stick을 직접 effort로 사용한다. 호스트의 카메라 보호가 이 경로까지 보장하지 않는다.

근거: [보정 로더](../../../firmware/vehicle/src/calibration_loader.cpp), [제어 상태기계](../../../firmware/vehicle/src/control.cpp), [보정 적용 도구](../../../scripts/apply_vehicle_calibration.py).

근거: [vehicle_config.hpp](../../../firmware/vehicle/src/vehicle_config.hpp), [전장 기록](../../build/03-electrical.md), [펌웨어 기록](../../build/04-firmware.md), PPT 8–11, 47p.

### Chassis & Measurement

차체 측정은 이환수, 센서 마운트 설계·장착은 김현준이 담당했다. 전장 및 센서 측정·디버깅은 E 담당자들과 협업했다. 

| 항목 | 값 | 측정/한계 |
|---|---|---|
| 휠베이스 | 0.535 m | 앞뒤 바퀴 중심 거리 |
| 뒤축 윤거 | 0.442 m | 앞축 윤거 미측정, 모델에서 뒤축 값 재사용 |
| 바퀴 반지름 / 폭 | 0.0975 / 0.06 m | 무부하 치수, 부하 반지름 미측정 |
| 차체 길이 / 폭 / 높이 | 0.92 / 0.46 / 0.30 m | 마스트 제외 |
| 최대 바퀴 조향각 | 안쪽 20°, 바깥 18° (최신 PPT 및 YAML 주석 일치) | 한 방향 기록, 도구 및 반복 조건 미확인; 이전 PPT의 15° 기록과 차이 있음 |
| 최소 회전 반경 | 1.955 m | 뒤축 중심 기록, 재측정 필요 |

`base_link`는 뒤축 중심 지면이며 +X 전방, +Y 좌측, +Z 상방이다. LiDAR는 앞 보닛 2단 마운트, D455는 후방 아치에 장착했다.

| 센서 | 위치 (x, y, z), m | 회전 및 한계 |
|---|---|---|
| D455 | (−0.060, 0, 0.488) | pitch 19°, roll 미반영 |
| LiDAR | (0.585, 0, 0.392) | yaw 180° (최신 YAML) |
| BNO085 | (0.285, +0.070, 0.1525) | YAML은 사진 기반 정렬, 최신 PPT는 bag 기반 축·부호 정상으로 보고; 반시계 회전 부호 검증, 전체 축 검증 미완료 |

기존 발표용 TF SVG와 HTML은 최신 LiDAR yaw 180° 변경 이전 자료이다. 재현 시 최신 센서 YAML을 기준으로 하며, 시각화 모델은 물리적 센서 보정의 증거가 아니다.

초기 ArUco 실험은 D455 1280×720 영상, DICT_4X4_50 ID 1, 80 mm 마커와 solvePnP를 사용했다. 16초 동안 159/159 프레임에서 마커를 검출했고 좌우 끝까지 두 번 움직였다. 왼쪽 −18.0° ±0.5°(23프레임), 오른쪽 +19.9° ±0.8°(29프레임), 순간 극값 −19.4°/+21.4°였다. 이는 초기 yaw 기반 핸들 회전각이며 실제 앞바퀴 각도나 최신 폐루프 정확도를 뜻하지 않는다. 원본 rosbag은 제출 스냅샷에 없으며 실제 바퀴각 변환 관계와 센서 TF 전체 축 검증은 미확정이다.

근거: [차량 YAML](../../../ros2_ws/src/mitt_description/config/vehicles/vehicle3.yaml), [센서 YAML](../../../ros2_ws/src/mitt_description/config/vehicles/vehicle3_sensors.yaml), PPT 13–23, 62p.

### Simulation & Validation

김현준이 실측 치수 Twin, 기능 테스트 및 CI, Twin–실차 비교를 담당했다. 차량 YAML을 URDF, 컨트롤러 및 Nav2 설정에 반영했다. Nav2 계획 반경은 실차 기록 1.955 m에 5% 여유를 적용한 2.05275 m이다(최신 PPT 표기 2.06 m; 실제 실행값은 별도 확인 필요)(양쪽 회전반경 중 큰 값을 사용해야 하나 반대쪽은 미측정). 기능 테스트는 YAML과 URDF·컨트롤러·Nav2 설정의 일치 및 하드웨어 브리지 변환을 검사한다.

기능 테스트 및 CI 결과는 §3 G1과 §4의 린터 실패 분석에 정리했다. 빈 바닥 Gazebo에서 0.5 m/s, 중앙 조향 입력 ±19°로 회전 시험을 수행한 기록이 있다. 회전 반경은 1.561 m로 실차 기록보다 20.2% 작았다.

12/21 headless Gazebo 시험에서 합성 `/joy` 입력을 사용한 deadman, 전진, 조향, LB 해제 정지의 4개 검사에 모두 통과했다. 실제 F710 장치나 실차 제동 시험은 아니다. [시험 JSON](../../build/evidence/vehicle3/gate5_launch_parity/20261221-005244_sim/drive_check.json). 최신 커밋의 전체 CI 및 clean build 결과, 실제 시험 공간 world, Twin SLAM 루프와 회전 시험 원본 궤적은 미확인이다.

근거: [CI](../../../.github/workflows/workspace.yml), [시뮬레이션 launch](../../../ros2_ws/src/mitt_bringup/launch/sim.launch.py), PPT 25–33p.

### Software & Autonomy

W 트랙은 전원이 공동 수행했다. 팀은 차량 펌웨어, mitt_hardware, mitt_perception, 기능 테스트와 CAD를 구현·확장했다. W의 세부 개인별 기여는 확인되지 않았다. 기존 수업 코드의 Ackermann controller odometry, EKF, SLAM, Nav2를 활용하고 실차 `mitt_hardware`와 센서 인터페이스를 통합했다. 

```text
F710 / Nav2 → twist_mux → Ackermann controller → mitt_hardware
  → /mitt/dbw/command → marker_steering → /mitt/dbw/effort_command
  → micro-ROS Agent → Teensy → MDDS30 → Motors
D455 → aruco_detector → /aruco/pose → marker_steering
Teensy → /mitt/dbw/teensy_status → marker_steering
  → /mitt/dbw/status → mitt_hardware → Odometry → EKF
IMU → EKF; LiDAR → SLAM / localization / costmap → Nav2
```

실차 플러그인의 `Bridge::command_to_dbw`는 좌우 앞바퀴 명령을 역 Ackermann 관계 `tan(δ)=2 tan(δL) tan(δR)/(tan(δL)+tan(δR))`로 중앙 조향각으로 환산하고, 후륜 각속도 평균에 바퀴 반지름을 곱해 속도 명령을 만든다. `Bridge::update_states`는 중앙각을 좌우 조향각으로 역변환하고 공유 엔코더 속도를 네 바퀴에 적용하여 위치를 적분한다. 이는 개별 바퀴의 실측이 아닌 기구학적 추정이다. 별도 bicycle odometry 노드의 구현 증거는 없으며 기존 Ackermann controller의 odometry를 사용한다. 상태가 오래되면 보고되는 바퀴 속도는 0이 되지만 `MittSystem::write`는 명령 발행을 계속한다. 따라서 상태 timeout 자체를 물리적 정지 보장으로 해석하지 않는다. 활성화 시 fresh status를 기다리고 비활성화 시 중립 명령을 발행한다. [Bridge](../../../ros2_ws/src/mitt_hardware/src/bridge.cpp), [MittSystem](../../../ros2_ws/src/mitt_hardware/src/mitt_system.cpp).

`marker_steering`은 TF 변환, 중앙 보정, 50 Hz 호스트 PID, timeout 및 stall guard를 구현한다. Teensy는 정규화된 effort(−1~1)를 받아 PWM을 처리한다. 호스트에서 카메라 각도와 MCU 상태를 결합하여 기존 `/mitt/dbw/status` 인터페이스를 유지한다. 최신 설정 Kp=4 (이전 2), Ki=Kd=0, deadband 약 1°, 최대 목표각 ±0.30 rad, 카메라 timeout 0.30 s, 명령 timeout 0.50 s, stall timeout 1.50 s, ratio=1.0은 실차 튜닝 완료값이 아니다.

호스트는 R_rel = R_base_marker × R_base_centerᵀ에서 atan2(R_rel[1,0], R_rel[0,0])에 ratio를 곱한다. 카메라 측정이 오래되면 effort와 speed를 0으로 발행하고, 목표 명령이 오래되면 발행을 중단해 MCU timeout에 맡긴다. 상태 결합은 MCU 상태 수신 콜백에서 수행되므로 50 Hz PID와 별개이다. MCU 상태 스케줄 16,667 µs(약 60 Hz), IMU 요청 10,000 µs(100 Hz)는 설정값이며 실측 주기가 아니다.

StallGuard는 effort 0.3 이상에서 1.5 s 동안 각도 변화가 0.026 rad 미만이면 해당 방향의 effort를 제한하며 1 s 후 재시도한다. 고장 래치나 물리적 전원 차단과 동일하지 않다. 카메라 측정이 유효하지 않으면 결합 상태의 조향각은 NaN이고 fault가 추가된다. `ratio` 주석은 marker/road-wheel 비율이라고 설명하지만 구현은 상대 yaw에 곱한다. 1.0 이외 값의 의미를 실제 각도 측정으로 확정해야 한다.

최신 EKF 설정은 50 Hz, 2D 모드로 Ackermann odometry의 vx/vy와 IMU의 yaw rate만 융합한다. 기존에 사용하던 wheel yaw rate와 IMU 절대 yaw 입력은 제외했다. 가속도는 융합하지 않는다. EKF가 odom→base_link, SLAM 또는 localization이 map→odom을 담당한다. 공분산은 실측 튜닝 전 값이다. 기존 depot 지도와 별도로 팀의 basement 계열 지도 10종이 추가되었다. 복구·채움 지도는 무수정 로드 게이트의 증거로 간주하지 않는다. [EKF 설정](../../../ros2_ws/src/mitt_localization/config/ekf_indoor.yaml).

LiDAR는 `/scan_raw`를 보정 노드에서 `/scan`으로 전달하고 유효하지 않은 거리 범위를 0.15–12.0 m로 보정한다. 최신 real launch는 footprint_mask를 기본 활성화하여 차량 footprint 내부 반사점을 NaN으로 마스킹한다. 최신 보정 노드는 306–311개로 달라지는 스캔을 고정 각도 격자로 재표본화한다. 실차 launch에 vehicle3용 marker_steering 및 micro-ROS Agent가 포함된다. 12/21 실행 비교에서 상위 컨트롤러 및 인터페이스 일치가 확인되었다. 실차 전용 marker_steering 등은 하드웨어 하위 계층으로 분류하여 팀 비교 도구에서 PASS를 기록했다. 엄격한 plugin-only 해석에서는 별도 노드 추가가 설계 변경이라는 한계가 남는다. [비교 결과](../../build/evidence/vehicle3/gate5_launch_parity/20261221-005406_real/compare.md).

근거: [marker_steering](../../../ros2_ws/src/mitt_control/scripts/marker_steering.py), [설정](../../../ros2_ws/src/mitt_control/config/marker_steering.yaml), [real.launch.py](../../../ros2_ws/src/mitt_bringup/launch/real.launch.py), [scan_range_fix](../../../ros2_ws/src/mitt_bringup/scripts/scan_range_fix.py), PPT 19–20, 35–36p.

## 3. Results

아래 표는 교수님 공식 보고서의 9개 Gate를 따른다. 12/20 수치는 [팀 실험 요약](../remaining_gates.md)에 기록된 값이며 해당 rosbag은 제출 스냅샷에 포함되지 않았다. 원자료가 있는 IMU 시험 및 12/21 G5 실행 스냅샷과 구분한다. 이전 실험 요약의 G1/G5 미완료 기록은 아래 최신 증거로 갱신하였다.

| Gate | Target | Measured | Trials | Procedure and conditions | Raw data |
|---|---|---|---|---|---|
| G1. `colcon build && colcon test` | clean, non-linter tests | 부분 검증: geometry 24 pass/1 skip, bridge 5 pass 기록; 12/21 headless teleop 4/4 PASS. 최신 전체 clean build 및 비린터 테스트 미입증 | headless 1회, 4단계; 전체 실행 횟수 미기록 | 합성 Joy 입력, Gazebo headless, `9d044a7`; 기존 기능 테스트와 별도 | [drive_check.json](../../build/evidence/vehicle3/gate5_launch_parity/20261221-005244_sim/drive_check.json), [CI](../../../.github/workflows/workspace.yml); 전체 테스트 로그 없음 |
| G2. `/mitt/dbw/status` rate | ≥50 Hz | 평균 57.9–60.0 Hz (12/20); 12/19 60.0 Hz. 평균 목표 도달, 연속성 미확정 | 12/19 8초 측정 1회 기록; 12/20 횟수 미확인 | micro-ROS 연결 및 bag 메시지 주기 분석; MCU 원본과 결합 토픽 각각의 최소 주기는 미기록 | [IMU 보고서](../../build/evidence/vehicle3/2026-12-19-imu-check.md), 팀 실험 요약; 12/20 bag 없음 |
| G3. USB session dropouts | 0 over ≥30 min | 정식 미측정; 250 ms 초과 상태 공백 8회(약 0.9–14초) | 30분 정식 시험 기록 없음 | 12/20 Nav2 bag의 메시지 간격 분석; 물리 USB 연결 해제 횟수와 동일하지 않음 | 팀 실험 요약; bag 및 Agent 로그 없음 |
| G4. Joystick to wheel latency | ≤100 ms p95 | 미측정: 기존 bag에 /joy 및 명령 토픽 누락 | 미기록 | 입력 시각과 실제 바퀴 응답 시각 비교 자료 부족 | 팀 실험 요약 |
| G5. Same launch, sim and hardware | plugin only | 팀 비교 PASS 8/8: 컨트롤러 2개 active, 인터페이스 18행, 컴포넌트 8행, 파라미터 및 URDF 일치(환경별 허용 차이 제외). 실차 전용 노드를 허용한 팀 판정이며 엄격한 plugin-only 충족은 미확정 | sim/real 각 1 snapshot | 12/21, `9d044a7`, sim headless/domain 미설정(기본 0), 실차 domain 13/바퀴 띄움/주행 없음 | [compare.md](../../build/evidence/vehicle3/gate5_launch_parity/20261221-005406_real/compare.md), [compare.json](../../build/evidence/vehicle3/gate5_launch_parity/20261221-005406_real/compare.json), [sim 기록](../../build/evidence/vehicle3/gate5_launch_parity/20261221-005244_sim/summary.md), [real 기록](../../build/evidence/vehicle3/gate5_launch_parity/20261221-005406_real/summary.md) |
| G6. Twin vs vehicle | within 10% | 부분 검증: 휠베이스 0% (입력값 일치), 조향 범위 비교 +9.5%/−6.7% (최신 PPT 및 YAML 기준), 호스트 중앙각 제한 17.2° vs Twin 개별 조향 joint 제한 20° (수치상 −14%, 서로 다른 각도 정의로 직접적인 성능 오차는 아님); 실차 조향 속도 및 지연 미측정. 반경 −20.2%는 추가 지표 | 좌우 회전 각 1바퀴 기록, 반복 횟수 미확인 | Gazebo 0.5 m/s, ±19°; 실차 반경 1.955 m는 임시 기록 | 기존 보고서, 팀 실험 요약; Twin 속도 제한 1.0 rad/s 및 명령 지연 18 ms 기록은 있으나 실차 대응값과 원본 궤적 없음 |
| G7. Odometry drift, 20 m straight | ≤2% | 미측정: 독립 20 m 기준 거리 시험 기록 없음 | 미기록 | 5 m 엔코더 보정은 독립 odometry 검증이 아님 | vehicle_config.hpp, 팀 실험 요약 |
| G8. Heading after 20 m figure-8 | ≤5° | 미측정: 닫힌 8자 경로와 외부 방향 기준 시험 기록 없음. 별도 약 4분 루프 IMU heading 오차 1.4–1.6°는 참고값(PPT 45p) | 미기록 | 시작·종료 heading 비교 자료 부족 | 팀 실험 요약 |
| G9. SLAM loop | ≥30 m, walls within 10 cm, unmodified Nav2 load | 부분 성공/미달: 46.8 m 왕복, 벽 오차 1–18 cm, Loop Closure 미발생, 정식 폐루프 및 무수정 로드 미입증 | 12/20 왕복 시험 기록, 전체 반복 횟수 미확인 | 같은 복도 왕복; 다른 경로 폐루프 아님 | [지도 파일](../../../ros2_ws/src/mitt_navigation/maps/), 팀 실험 요약; bag 없음 |

G5는 팀 비교 기준 통과, G2는 평균 주기 목표 도달이다. G1은 부분 검증이며 G3·G4·G7·G8은 정식 미측정, G6는 부분 검증(추가 회전반경 지표 미달), G9는 부분 달성 및 기준 미달이다. `mitt_bench` 독립 패키지와 실제 복도 world는 저장소에 확인되지 않았다. G5 비교 도구는 별도 스크립트로 구현되었다. 공식 요구사항은 모든 측정값을 `docs/build/` 기록 시트에도 남기는 것이며, 증거 파일 추가와 기록 시트의 전체 갱신은 구분한다.

### G5 execution parity and headless teleop

12/21 00:52–00:54 KST, `9d044a7`에서 sim과 실차의 실행 상태를 각각 한 번 수집했다. 환경 및 작업 트리는 [sim env](../../build/evidence/vehicle3/gate5_launch_parity/20261221-005244_sim/env.txt), [real env](../../build/evidence/vehicle3/gate5_launch_parity/20261221-005406_real/env.txt)에 기록되어 있다. 비교 결과는 8/8 PASS이다. 두 env.txt에는 미추적 파일이 기록되어 있어 clean checkout 시험으로 간주하지 않는다.

비교 대상은 컨트롤러, command/state 인터페이스, 하드웨어 컴포넌트, 컨트롤러 파라미터, 설정 파일, URDF, 공통 상위 노드 및 환경별 전용 노드의 8개 항목이다. 파라미터 28개는 허용 차이(use_sim_time, /clock QoS, robot_description)를 제외하고 일치했으며 URDF는 hardware/gazebo 블록 외 차이가 없었다. 상세 판정과 원자료는 G5 행의 compare.md 및 compare.json에 연결하였다.

실차 전용 `/mitt_hardware`는 플러그인이 생성한 ROS 노드이며 패키지 자체와 구분한다. `/marker_steering`, `/aruco_detector`, `/camera/camera`, `/mitt_teensy`, `/rplidar`, `/scan_range_fix`도 실차에만 존재한다. 팀 비교 기준은 이들을 하위 계층으로 허용한다. 비교 도구는 환경별 노드의 이름을 허용 목록과 대조하며 실제 의존 관계를 동적으로 검증하지 않는다. 따라서 상위 인터페이스 일치의 증거이지 모든 launch 구성 또는 실차 주행 성능의 동일성을 의미하지 않는다.

| Headless teleop 단계 | 시간 | 오도메트리 직선 변위 | 결과 |
|---|---:|---:|---|
| Deadman 해제, stick 중립 | 2 s | 약 0 m | PASS |
| LB + 전진 | 3 s | 1.495 m | 최종 0.5 m/s, PASS |
| LB + 전진 + 좌측 조향 | 3 s | 1.431 m | 방향 변화 55.78°, PASS |
| 전진 입력 중 LB 해제 | 3 s | 0.005 m | 최종 약 0 m/s, PASS |

합성 Joy 입력(약 20 Hz)과 `/ackermann_steering_controller/odometry`에 기반한 1회 시험이다. 이동 거리는 각 단계 시작·종료 위치의 직선 변위이며 곡선 경로 길이 또는 Gazebo ground truth가 아니다. 판정 기준은 정지 변위 <0.05 m, 전진 변위 >0.2 m, 회전 절댓값 >5°, LB 해제 단계 종료 속도 절댓값 <0.05 m/s이다. 실제 F710 지연(G4), 실차 정지 거리 또는 RC 회수 시험으로 대체하지 않는다. 원자료: [drive_check.json](../../build/evidence/vehicle3/gate5_launch_parity/20261221-005244_sim/drive_check.json), [비교 결과](../../build/evidence/vehicle3/gate5_launch_parity/20261221-005406_real/compare.md).

### Additional measured results

| 항목 | 결과 | 조건 및 증거 |
|---|---|---|
| 엔코더 보정 | 5 m / −279 raw counts, 0.017921 m/count | 기존 보고서의 유효 2회 기록, 원본 로그 없음 |
| ArUco 검출 | 159/159 frames, 약 10 Hz | 16초 초기 실험; 실제 바퀴각 정확도는 미검증 |
| IMU 주기 | 100.2 Hz | 12/19 8초 측정 기록 |
| IMU 정지 yaw | 87.6–87.7° | 손으로 회전하기 전 약 4.1초 |
| IMU 회전 | yaw 193.0°, gyro 적분 191.3° | 반시계 수동 회전 1회; 10 Hz 표본, 외부 각도 기준 없음 |
| ArUco 결합 DBW 상태 | MCU 조향각 NaN → 결합 상태 0.023163 rad (약 1.327°) | 12/21 정지 실차, mode 0, speed 0, faults 0; 서로 다른 시각의 메시지 각 1개. [원자료](../../build/evidence/vehicle3/gate5_launch_parity/20261221-005406_real/dbw_status.txt); 정확도 및 동시 비교 아님 |
| Nav2 목표 도달 | 0/5, 최단 접근 거리 1.16 m | 12/20, 0.6 m 이내 도달 기준; 팀 실험 요약, 원본 bag 없음 |

IMU 원자료: [회전 로그](../../build/evidence/vehicle3/2026-12-19-imu-ccw-rotation.log), [시험 조건 및 분석 코드](../../build/evidence/vehicle3/2026-12-19-imu-check.md). 절대 회전 정확도, 시계 방향, 90° 기준, 360° 복귀, 60초 드리프트는 미검증이다.

### Hardware and safety gates

기준: [DBW 수치 계약](../../design/dbw.md#12-numeric-interface-contract), [안전 기준](../../design/safety.md), [조향 시험](../../build/04-firmware.md).

| Gate | Target | Result / evidence |
|---|---|---|
| Steering steady-state / RMS | ≤1° / ≤1.5° | 미측정; 독립 실제 바퀴각 기준 부족 |
| 10° step / overshoot | 90% 도달 ≤400 ms / ≤15% | 미측정; step 응답 원자료 없음 |
| Steering loop | ≥200 Hz | MCU 루프 200 Hz 설정, 대체 호스트 50 Hz 설정 및 초기 카메라 약 10 Hz; 기존 조향 요구 미충족 |
| Two override layers | RC 회수 ≤200 ms 및 MCU 장애 시 하드웨어 회수 | 논리 테스트와 기존 부분 시연 기록; 최신 통합 시험 및 시간 측정 없음 |
| E-stop / failsafe | 트랙션 차단 ≤200 ms, 10/10회, 노트북 OFF에서도 동작 | 기존 부분 시연 기록; 차단 시간·반복 성공률 및 최신 전체 matrix 미확인 |
| 조향 범위 / 명령 주기 | 바퀴 ±22.5°, 명령 ≥50 Hz | 호스트 중앙각 ±17.2° 및 50 Hz 설정; 실제 바퀴 범위와 명령 주기 미측정 |
| 명령 상실 / PWM frame | 500 ms 초과 안전 정지, Stage 1 frame rate 측정 및 신호 상실 정지 | timeout 구현 및 PWM 설정은 존재; 실제 정지·중립 동작과 frame rate 미검증 |
| 조향 backlash / drift / 외란 복귀 | 양방향 접근 차이 기록, 30분 drift ≤0.5°, 목표각 복귀 | 정량 시험 기록 없음 |
| Bring-up Stage 0–5 | 순차 통과 | 연속 통과 단계와 날짜 미확인 |
| Chassis V1–V3 | stall current, sensor shaft travel, shaft diameter | V2 일부 기록, V1/V3 미기록 |

Stage 5 통과 증거가 없으므로 바닥 주행 시연 승인을 주장하지 않는다. 공식 최종 시연 규정에 따라 Stage 5 미통과 시 바닥 주행은 금지되며, 감독하에 스탠드 시연으로 제한한다. 과거 바닥 시험 기록은 안전 승인 증거가 아니다. MCU 정지 시 릴레이가 STOCK으로 복귀할 수 있어 Pololu 신호 선택만으로 실제 모터의 DBW 제어권이 유지된다고 단정할 수 없다. [안전 기준](../../design/safety.md).

### Merge ladder, as it happened

날짜는 공식 예정일이다. 당시 실제 시연 내용은 확인되지 않았으며 아래 Shown 열은 후속 증거를 별도로 표시한다.

| Merge | Date | Shown / subsequent evidence | Not shown, and why |
|---|---|---|---|
| 1 — Electrical + Chassis | 11/23 | 당시 시연 미확인; 전장 제작, 릴레이 부분 시연 기록, 후속 엔코더 보정 및 IMU 시험 | AS5600 신뢰성 및 폐루프 정량 검증 미완료 |
| 2 — Simulation + Software | 11/30 | 당시 시연 미확인; 실측 Twin, 기능 테스트 및 회전 비교, 후속 headless 4/4 PASS | 동적 10% 비교 일부 미달, 속도·지연 미측정 |
| 3 — ADR-SW4 | 12/07 | 당시 시연 미확인; 실차 플러그인, 후속 12/19–20 DBW 통신 측정 및 12/21 G5 비교 8/8 PASS | 당시 시연 증거 및 RC 회수 시간 검증 부족; 엄격한 plugin-only 해석의 한계 |
| 4 — full integration | 12/14 | 당시 시연 미확인; 후속 12/20 SLAM 지도 생성 및 Nav2 5회 시험 | 정식 폐루프 미달, 목표 도달 0/5, 안전 단계 미확인 |

개발 및 시험은 Merge 4까지 진행했지만 각 Merge의 공식 통과를 입증하지 못했다.

## 4. Failure analysis

### AS5600 steering feedback was inconsistent

- **Observed:** 조향 위치에 따라 RAW 값이 일관되게 변화하지 않았고 자기장 이상이 반복되었다. 기존 조향 폐루프를 신뢰할 수 없었다.
- **Subsystem:** C — 킹핀 자석·센서 마운트, E — AS5600 읽기 및 조향 피드백.
- **Evidence:** 12/19 누적 로그 18,601행 중 NO MAGNET 1,065(5.7%), TOO WEAK 14,928(80.3%), 기타 2,608(14.0%). 자기장 이상 두 분류 합계 15,993행(86.0%). AGC 128 및 STATUS 0x33/0x37 관측. 12/14–19의 26개 비교 구간에서 RAW 범위가 변화했다. 예: 3278–3396, 3188–3449, 3477–3758. 12/19 위치별 RAW는 왼쪽 3460, 중앙 3556, 오른쪽 3524(+96, −32)로 단조성이 성립하지 않았다. 26개 구간은 독립 반복 시험이 아니며, 일부 구간은 기존 추출 기준(변화폭 100–650 counts)과 불일치해 반복성 평가에 사용하지 않았다. AGC 128은 기존 집계에서 16,502행이었다. 자석 Ø4.04×1.63 mm, Br 1.2 T 가정의 자기장 모델은 약 0.7–2.1 mm의 유효 간격을 추정했다. 실제 간격·진동은 측정하지 않았으므로 작은 자석, 체결 오차, 진동은 추정 원인이다.
- **Change:** D455 + ArUco로 피드백을 변경하고 TF 및 중앙 보정, 호스트 PID 50 Hz, 외부 effort 인터페이스와 상태 결합을 구현했다.
- **Outcome:** 대체 제어 코드 구현. 초기 마커 검출 159/159 프레임 기록은 있으나 최신 실차 조향 추종·안전 성능은 미검증이다. 12/21 정지 상태에서 결합 조향각 0.023163 rad를 확인했으나 정확도 시험은 아니다. 실제 바퀴각 기준 보정과 마커 손실·timeout 안전 시험은 미완료이다.

근거: PPT 16–20, 51–54p; [vehicle_config.hpp](../../../firmware/vehicle/src/vehicle_config.hpp). 해당 누적 로그 집계는 기존 보고서의 분석 기록이며 제출 스냅샷에 원본과 추출 코드가 없어 독립 재검증하지 못했다.

### LiDAR scan limits were invalid and driver aborted

- **Observed:** `range_max=0.0`, `angle_compensate=true`에서 `std::bad_array_new_length`로 드라이버 종료. 거리 필터에서 스캔 점이 제거될 수 있었다.
- **Subsystem:** LiDAR firmware / rplidar_ros / ROS2 perception.
- **Evidence:** 레포 README 및 보정 노드 주석에 2026-12-02, firmware 1.20, rplidar_ros 2.1.4의 scan-mode 질의 빈 목록 문제가 기록되어 있다. 코드 주석은 A1M8, PPT는 A2로 표기한다. 오류 발생 장비의 정확한 모델과 원본 오류 로그는 미확인이다.
- **Change:** `angle_compensate=false`, `/scan_raw → scan_range_fix.py → /scan`, 잘못된 거리 범위만 0.15–12.0 m로 보정. 실차 launch에 연결.
- **Outcome:** 우회 코드 및 launch 통합 완료. 펌웨어 자체 수정은 아니다. 후속 실차 지도 생성 기록은 있으나 이 변경만의 개선 효과를 분리한 비교 로그는 없다.

근거: [README](../../../ros2_ws/README.md), [보정 코드](../../../ros2_ws/src/mitt_bringup/scripts/scan_range_fix.py), [real launch](../../../ros2_ws/src/mitt_bringup/launch/real.launch.py), PPT 55p.

### Digital Twin turned with a smaller radius than the vehicle record

- **Observed:** 실차 기록 1.955 m 대비 Gazebo 1.561 m(−20.2%); 안쪽 바퀴 +9.5%, 바깥 −6.7%(실차 20°/18°, Twin 21.9°/16.8°).
- **Subsystem:** C/S — 차량 기구학 파라미터 및 조향각 변환.
- **Evidence:** 휠베이스 0.535 m, 중앙 조향각 19° 가정에서 이론 반경 `L/tan(19°)=1.554 m`로 Gazebo와 약 0.5% 차이. 핸들 마커각을 중앙 조향각으로 가정했고 앞축 윤거 대신 뒤축 값을 사용했다. 실차 반경은 재측정이 필요한 기록이다.
- **Change:** 비교 및 원인 후보 분석까지 수행. 앞축 윤거, 좌우 회전 반경 및 핸들–바퀴각 관계의 재측정과 보정은 미완료이다.
- **Outcome:** 모델링 오차 미해결. 실제 수정 및 재실험 결과 없음. 최신 PPT와 YAML의 바깥 18°를 기준으로 16.8°는 −6.7%이다. 이전 PPT의 15° 기준 +12%는 과거 기록의 불일치로 남기며 원본 측정은 미확인이다. 회전 반경은 추가 비교 지표이며 공식 4개 Twin 지표 전체의 통과를 의미하지 않는다.

근거: PPT 30–31, 43, 62p; 차량 YAML. Gazebo 원본 궤적과 실차 측정 로그는 제공되지 않았다.

### ROS2 lint failures remained in the full test suite

- **Observed:** 전체 colcon test에 62개 실패가 기록됨.
- **Subsystem:** S/W — ROS2 CI 및 코드 스타일 검사.
- **Evidence:** 최신 PPT 27p의 수정 전 153개 및 수정 후 163개 중 각각 62개 실패, 팀 실험 요약의 이전 125개 중 62개 실패 기록. Geometry는 16 pass/1 skip에서 24 pass/1 skip으로 증가했고 bridge는 5 pass 유지로 보고되었다. 서로 다른 집계이며 전체 원본 로그가 없어 동일 시험으로 합산하지 않는다.
- **Change:** 기능 테스트를 CI에서 분리하여 검사.
- **Outcome:** 이전 호스트 검증 기록에서는 marker_steering_core 15개 및 calibration 적용 스크립트 5개, 총 20개 Python 테스트가 통과했다. C++ vehicle control 회귀 테스트와 bench 테스트 실행 파일 4개도 정상 종료했다. 이는 호스트에서의 순수 로직 검증이다. ROS 전체 빌드나 하드웨어 시험은 아니다. 기능 테스트 통과 기록은 있으나 린터 실패는 미해결. 최신 전체 테스트 로그는 미확인이다.

### LiDAR scan size changed between revolutions

- **Observed:** 스캔 길이가 306–311개로 달라져 SLAM Toolbox가 첫 스캔 이후 지도를 갱신하지 못한 현상이 코드 주석에 기록되었다.
- **Subsystem:** LiDAR driver / scan preprocessing / SLAM.
- **Evidence:** [scan_range_fix.py](../../../ros2_ws/src/mitt_bringup/scripts/scan_range_fix.py)의 최신 주석과 재표본화 구현.
- **Change:** 고정 각도 격자에 유효한 최근접 반환값을 배치하고 빈 sector는 +inf로 처리했다. LiDAR 장착 방향 변경에 맞춰 yaw를 180°로 수정했다.
- **Outcome:** basement 계열 지도 10종이 저장되었다. 단독 수정 전후 bag이 없어 인과 효과 및 지도 정확도 개선량은 미확정이다.

### Steering stall guard tripped during ordinary ground steering

- **Observed:** 바닥에서 느린 조향이 기존 0.5초/2° 걸림 조건에 걸렸다. RC 직접 경로와 MCU 경유 경로의 방향 불일치도 기록되었다.
- **Subsystem:** host steering control / firmware manual control.
- **Evidence:** [marker_steering.yaml](../../../ros2_ws/src/mitt_control/config/marker_steering.yaml), [control.cpp](../../../firmware/vehicle/src/control.cpp).
- **Change:** Kp 2→4, stall timeout 0.5→1.5초, movement 2→1.5°로 변경하고 RC polarity 처리를 수정했다.
- **Outcome:** 코드 수정은 확인되지만 정량 응답 및 보호 성능은 미검증이다. 걸림 감지 시 조향 effort만 제한하고 구동은 계속될 수 있으므로 안전 정지와 동일하지 않다.

### DBW status gaps interrupted continuous feedback

- **Observed:** 12/20 bag에서 250 ms 초과 공백 8회, 약 0.9–14초 공백이 보고되었다.
- **Subsystem:** micro-ROS / USB serial / 상태 전달 경로.
- **Evidence:** [팀 실험 요약](../remaining_gates.md) G2/G3. 물리 USB 로그는 없음.
- **Change:** 상태 stale 처리 및 timeout 경로가 코드에 존재한다. USB 공백 자체를 해결한 변경은 확인되지 않았다.
- **Outcome:** 평균 상태 주기는 목표를 넘었지만 30분 무중단 조건은 미검증이다. Teensy 재시작 또는 USB 재연결은 원인 후보이며 확정하지 않는다.

### ArUco steering scale and localization error

- **Observed:** 12/20 주행 데이터 분석에서 ArUco 조향각은 IMU 기반 추정값 대비 약 1.45배, Wheel Odometry 회전량은 30–38% 과대 추정되었다.
- **Subsystem:** marker steering / Ackermann odometry / EKF.
- **Evidence:** 최신 PPT 18, 20, 43, 45, 54, 57p. 별도 루프에서 IMU heading 오차 1.4–1.6°, SLAM heading 오차 8.7–11.6°로 보고되었다. IMU 기반 추정은 독립 바퀴각 참값이 아니며 원본 bag 및 분석 조건의 상세 기록은 미확인이다.
- **Change:** 상대 마커각에 곱하는 보정 후보 `1/1.45 ≈ 0.69`를 도출했다. 최신 코드의 ratio는 1.0으로 유지된다. EKF에서 wheel yaw rate 및 IMU 절대 yaw를 제외하고 wheel vx/vy와 IMU yaw rate를 사용하도록 변경했다.
- **Outcome:** 보정 후보 도출 및 EKF 설정 변경은 완료했으나 ratio 0.69의 적용·실차 재검증 및 독립 바퀴각 보정은 미완료이다. 별도 루프 결과는 공식 G8의 20 m figure-8 시험을 대체하지 않는다.

### LiDAR extrinsic mismatch

- **Observed:** 실차 기록의 LiDAR yaw 180°와 이전 저장소 yaw 0°가 불일치했다.
- **Subsystem:** sensor extrinsics / TF / localization.
- **Evidence:** 최신 PPT 56p의 동일 bag 오프라인 재처리에서 yaw 0° 적용 시 heading 오차 −131°, 위치 오차 19 m가 보고되었다. 원본 bag, 오차 기준 및 분석 스크립트는 미확인이다.
- **Change:** [센서 YAML](../../../ros2_ws/src/mitt_description/config/vehicles/vehicle3_sensors.yaml)에 yaw 180°를 반영했다. 위치와 Z축은 유지된다.
- **Outcome:** 설정 불일치는 수정되었으나 수정 후 실차 재주행 성능은 미검증이다.

### SLAM map and Nav2 goal tests did not meet acceptance criteria

- **Observed:** 46.8 m 왕복에서 벽 오차 1–18 cm; Nav2 목표 5회 모두 0.6 m 이내 도달 실패, 최단 접근 1.16 m.
- **Subsystem:** localization / SLAM / navigation / DBW integration.
- **Evidence:** [팀 실험 요약](../remaining_gates.md) G9 및 Nav2 항목, [지도 파일](../../../ros2_ws/src/mitt_navigation/maps/). 원본 bag과 action 상태·초기 pose 기록은 미포함이다.
- **Change:** EKF를 wheel vx/vy 및 IMU yaw rate 기반으로 변경하고 SLAM·Nav2 실행 스크립트를 추가했다. Nav2 lifecycle 응답 timeout에 대한 재시작 로직도 추가했다.
- **Outcome:** 지도 저장은 달성했지만 정식 폐루프와 무수정 지도 로드, 목표 도달은 입증되지 않았다. 초기 위치, 통신 공백, 조향 추종, 위치 추정 오차의 개별 영향은 분리하지 못했다. 재시작 로직의 성공률도 미측정이다.

### SLAM scan matching parameter optimization

- **Observed:** 기존 scan matching 설정에서 위치 및 방향 오차가 발생했다.
- **Subsystem:** SLAM Toolbox scan matching.
- **Evidence:** 최신 PPT 58p의 동일 rosbag 오프라인 재처리 결과. 원본 bag과 분석 스크립트는 미포함이며 오차 산출 기준 및 반복 횟수는 미확인이다.
- **Change:** 다음 네 파라미터를 조정했으며 변경 후 값은 최신 [slam_toolbox.yaml](../../../ros2_ws/src/mitt_navigation/config/slam_toolbox.yaml)과 일치한다.

| Parameter | Before | After |
|---|---:|---:|
| distance_variance_penalty | 0.5 | 0.1 |
| angle_variance_penalty | 1.0 | 0.01 |
| minimum_angle_penalty | 0.9 | 0.3 |
| minimum_distance_penalty | 0.5 | 0.3 |

- **Outcome:** 팀 발표 기록상 방향 오차 7.6° → 1.4°(81.6% 감소), 위치 오차 0.30 → 0.18 m(40% 감소). 동일 데이터 재처리 결과이며 독립 실차 재주행 또는 일반화 성능을 입증하지 않는다. Loop Closure는 발생하지 않았으며 G9 판정은 변경하지 않는다.

### Failures we did not fix

미해결 기술 문제는 실제 바퀴각 보정과 폐루프 조향, 통신 공백, Twin 동적 오차, 지도 정확도 및 Nav2 목표 도달이다. 전체 안전 시험, 30분 USB 안정성, 최신 clean build, 20 m 직진·8자 시험은 증거가 부족하다. 독립 `mitt_bench` 패키지는 구현되지 않았으며 G5 전용 도구만으로 전체 성능 측정을 대체할 수 없다.

## 5. Reproduction

기준은 팀 Fork의 `19da4bc96582aff529afd01e36fd2994be820e6c`이다. 실제 Fork URL은 ZIP에서 확인되지 않았다. 아래는 소스에 존재하는 실행 진입점이며 독립적인 실차 재현 성공 기록은 아니다. 실차 구동은 안전 Stage 순차 통과 및 감독하에서만 허용한다.

### Build and simulation

팀 Fork를 clone한 뒤 레포 루트에서 실행한다(상단 Fork URL 확인 필요). Ubuntu 22.04 / ROS 2 Humble / Gazebo Harmonic 환경과 README의 의존성이 필요하다.

```bash
git checkout 19da4bc96582aff529afd01e36fd2994be820e6c
source /opt/ros/humble/setup.bash
source ros2_ws/setup_env.sh
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
colcon test --packages-select mitt_description mitt_hardware --ctest-args -R '^functional_'
colcon test-result --verbose
cd ..
unset MITT_VEHICLE ROS_DOMAIN_ID
source ros2_ws/setup_env.sh
ros2 launch mitt_bringup sim.launch.py vehicle:=3
```

### Firmware and sensor-only checks

트랙션 전원을 분리한 상태에서 차량 3용 펌웨어를 빌드한다. 기존 시험 당시 펌웨어를 재현하는 명령은 아니며, 최종 펌웨어 버전과 안전 승인 확인 없이 업로드하거나 구동하지 않는다.

```bash
pio run -d firmware/vehicle -e vehicle3
# 실제 업로드는 담당자 승인 및 펌웨어 버전 확인 후에만 수행
# pio run -d firmware/vehicle -e vehicle3 -t upload
MITT_VEHICLE=3 source ros2_ws/setup_env.sh
export ROS_LOCALHOST_ONLY=0  # 격리된 실차 시험 네트워크에서만, 모든 터미널 동일
```

최신 통합 스크립트는 실차용 환경과 장치 preflight를 설정한다. 먼저 명령 출력만 확인한다.

```bash
DRY_RUN=1 bash ros2_ws/bringup/launch_slam_mapping.sh
DRY_RUN=1 MAP=basement9 bash ros2_ws/bringup/launch_navigation.sh
```

DRY_RUN은 실제 센서 노드를 실행하지 않는다. 트랙션 전원을 분리한 상태에서 별도 터미널에 동일한 차량 환경을 설정하고 `ros2 launch mitt_bringup real.launch.py vehicle:=3 camera:=false rviz:=false` 및 `ros2 launch mitt_perception aruco.launch.py rviz:=false`를 실행한 뒤 센서 확인을 진행한다. real.launch.py는 내부에서 use_sim_time=false를 설정하며 별도 카메라 launch와 중복 실행하지 않는다. 각 터미널의 차량 환경을 일치시킨다. 실제 바퀴를 직진 위치에 놓고 트랙션 전원을 차단한 상태에서 ArUco 중앙 보정을 수행한다.

```bash
ros2 service call /marker_steering/set_center std_srvs/srv/Trigger
ros2 topic hz /aruco/pose
# 다음 hz 명령은 각각 별도 터미널에서 실행
ros2 topic hz /mitt/dbw/teensy_status
ros2 topic hz /mitt/dbw/status
ros2 topic hz /imu/data
ros2 topic hz /scan
```

### G5 evidence reproduction

저장된 증거는 차량 없이 재비교할 수 있다. 비교 도구가 결과 파일을 다시 쓰므로 원본 보존을 위해 임시 복사본에서 실행한다. 레포 루트에서 다음 명령을 실행한다.

```bash
P=docs/build/evidence/vehicle3/gate5_launch_parity
TMP=$(mktemp -d)
cp -a "$P/20261221-005244_sim" "$P/20261221-005406_real" "$TMP/"
python3 ros2_ws/bringup/gate5_tools.py compare "$TMP/20261221-005244_sim" "$TMP/20261221-005406_real"
```

새 시험은 [sim 스크립트](../../../ros2_ws/bringup/launch_gate5_sim.sh)로 headless 시험을 실행한 뒤, 감독하에 트랙션 전원을 분리하고 바퀴를 띄운 상태에서 CH6을 KILL(1000)에 두고 [real 스크립트](../../../ros2_ws/bringup/launch_gate5_real.sh)로 정지 상태를 수집한다. 두 스크립트는 장치 및 패키지 사전 검사를 수행한다. 실차 구동 명령을 시험하지 않는다.

```bash
bash ros2_ws/bringup/launch_gate5_sim.sh
MITT_VEHICLE=3 bash ros2_ws/bringup/launch_gate5_real.sh
```

기존 시험 환경은 ROS Humble, Gazebo Sim 8.15.0, gz_ros2_control 0.7.21이었다. Harmonic용 플러그인이 별도 workspace에 있으면 `GZ_ROS2_CONTROL_PREFIX`를 설정한다. 새 시험 결과와 기존 `9d044a7`의 결과를 구분한다. 기존 실차 기록의 포트는 `/dev/ttyACM0`, LiDAR는 `/dev/mitt_lidar`였다. 장치 이름은 환경마다 달라질 수 있다.

### Mapping and navigation entry points

[SLAM 실행 스크립트](../../../ros2_ws/bringup/launch_slam_mapping.sh)는 ArUco, real bringup, teleop, SLAM 및 지도 저장을 통합한다. [Navigation 실행 스크립트](../../../ros2_ws/bringup/launch_navigation.sh)는 저장 지도, AMCL, EKF, Nav2를 연결하고 lifecycle 시작 실패 시 재시도한다. 아래 명령은 안전 승인 후의 재현 진입점이며 현재 바닥 주행을 권고하는 절차가 아니다.

```bash
MAP_NAME=vehicle3_validation BAG=1 bash ros2_ws/bringup/launch_slam_mapping.sh
# 별도 세션에서 기존 지도 기반 localization만 확인
MAP=basement9 NAV2=0 bash ros2_ws/bringup/launch_navigation.sh
# 안전 승인 및 초기 위치 확인 후 별도 세션에서 Nav2 실행
# MAP=basement9 NAV2=1 bash ros2_ws/bringup/launch_navigation.sh
```

`basement9`는 저장소에 존재하는 지도 예시이며 12/20 목표 시험에 실제 사용한 지도라고 확정하지 않는다. RViz 2D Pose Estimate로 초기 위치 및 방향을 실제 위치와 맞추고 위치 추정이 안정된 뒤에만, 안전 승인하에서 Nav2를 실행한다. 12/20의 실제 시작 위치·방향 및 지도 파일 조합은 확인되지 않았다. 또한 지도 무수정 로드와 Nav2 목표 성공은 별도 검증 항목이다. 스크립트 기본 bag만으로 모든 Gate를 분석할 수 없으므로 [팀 실험 요약](../remaining_gates.md)의 확장 토픽 목록을 사용한다.

### What is set outside the repository

- Vehicle 3: `ROS_DOMAIN_ID=13`, Fast DDS, `GZ_VERSION=harmonic`. 기본 setup과 달리 최신 실차 스크립트 및 IMU 시험은 `ROS_LOCALHOST_ONLY=0`을 사용한다. 관련 프로세스 환경을 일치시키며, ROS_LOCALHOST_ONLY=0은 격리된 시험 네트워크에서만 사용한다.
- udev `/dev/mitt_dbw`, `/dev/mitt_lidar`, D455 USB 권한(최신 PPT 61p의 `/dev/mitt_camera` 별칭은 실제 환경 확인 필요), dialout/input 권한 및 F710 장치 접근. Docker에서는 `/dev/input` 전달 및 input 그룹 권한을 확인한다.
- 중앙 보정 파일 `~/.ros/mitt_marker_steering_center.yaml`; 펌웨어 설정은 [platformio.ini](../../../firmware/vehicle/platformio.ini), 호스트 설정은 [marker_steering.yaml](../../../ros2_ws/src/mitt_control/config/marker_steering.yaml).
- 최종 업로드 커밋, 실제 OS 패키지 버전 및 중앙 보정 파일은 미확인이다. 외부 `misc/twin_docker`, `materials/slam_nav2/scripts/`와 원본 bag이 저장소에 없어 해당 과거 시험의 독립 재분석은 제한된다.

### What a reader outside the track got stuck on when they followed this

다른 트랙 팀원이 clean clone에서 독립 재현한 기록은 확보되지 않았다. 따라서 재현 성공을 주장하지 않는다. 확인된 재현 제약은 외부 보정 파일, 장치 권한, ROS 환경 일치, 원본 bag 및 분석 스크립트 미포함이다.

## AI assistance

기존 보고서에 기록된 ChatGPT/Codex 사용 범위는 펌웨어 및 ROS 2 코드 검토·수정 지원, 오류 분석, AS5600 로그 분리·시각화, 발표 및 보고서 작성 지원이다. ChatGPT는 공식 양식 대조, 코드·실험 기록 검토, 결과표 및 재현 절차 작성에도 사용하였다. 실제 제작 및 실험은 팀원 수행 기록을 바탕으로 서술했으며 AI가 새로 실차 시험이나 전체 ROS 빌드를 수행한 것은 아니다. 개인별 추가 AI 사용 내역은 확인되지 않았다.
