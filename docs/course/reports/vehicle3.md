# Vehicle 3 — Final Report

|                                   |                                                                                                            |
| --------------------------------- | ---------------------------------------------------------------------------------------------------------- |
| Team                              | MRider 3팀                                                                                                 |
| Members and tracks                | 황욱조 — E; 이환수 — E/C; 류승지 — E; 이용수 — E; 김현준 — E/C/S; W — 전원 공동 수행 (실제 수행 역할 기준) |
| Fork                              | [https://github.com/HJkim0726/mrider-team3](https://github.com/HJkim0726/mrider-team3)                     |
| Fork commit this report describes | `dd80859570d541477295ec421d5b07bc3f9279f3`                                                                 |
| Commit hash note                  | 12/21 작성자 정보만 재작성하여 해시 변경(파일 내용 동일): 19da4bc→c7949cc, 2e1e044→d1cc7c2, 9d044a7→67b2868. gate 5 원본 기록(env.txt 등)은 옛 해시로 남아 있음 |
| Firmware commit on the vehicle    | 12/19 IMU 시험: `4fa789c` + 미커밋 작업 트리. 최종 차량 업로드 커밋은 미확인                               |
| Bring-up stage passed             | 연속 통과한 최종 Stage 및 날짜 미확인. Stage 5 승인 증거 없음                                              |

2026년 12월 21일 | 최종 개발 및 시험 결과

## 1. Approach

[공식 software.md §8](../../design/software.md#8-semester-1-scope-and-software-acceptance-gates)의 필수 목표는 신뢰 가능한 DBW, 작동하는 Twin, 실내 SLAM 지도이며 Nav2 goal-seeking은 stretch goal이다. 목표는 순정 전동 차량을 연구·교육용 Drive-by-Wire(DBW) 플랫폼으로 개조하고, 실측 기반 Digital Twin과 ROS 2 제어 인터페이스를 연결하여 수동 주행, 위치 추정, 지도 작성 및 자율주행을 단계적으로 검증하는 것이었다. 개발 과정에서는 자율주행보다 사람의 제어권 회수와 비상정지를 우선하였다.

| Track                       | 초기 목표                                                  | 실제 진행 및 변경                                                                                                   |
| --------------------------- | ---------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------- |
| E — Electrical & Firmware   | Teensy 4.1, micro-ROS, MDDS30, 센서, 릴레이 및 RC override | 전장 구성 및 펌웨어 구현. AS5600 신뢰성 문제로 조향 PID를 호스트로 이전                                             |
| C — Chassis & Measurement   | 차체 실측, 센서 장착, 좌표계 정의                          | 실측 YAML 및 센서 마운트 반영. 마스트 대신 보닛 LiDAR와 후방 D455 사용                                              |
| S — Simulation & Validation | 실측 기반 Gazebo Twin, 기능 테스트, 실차 비교              | 치수 및 기능 테스트, 회전 주행 비교 수행. 지도 기반 근사 시험 공간 World 구현, 전체 동적 비교 미완료                |
| W — Software & Autonomy     | ros2_control 실차 인터페이스, teleop, odometry, SLAM, Nav2 | 기존 상위 인터페이스 유지, 카메라 조향 노드와 LiDAR 보정 통합. 실차 SLAM 지도 저장 및 Nav2 목표 위치 도달 시험 수행 |

AS5600의 자기장 이상과 비단조 출력으로 MCU 내부 조향 폐루프를 카메라 기반 호스트 제어로 전환하였다. 실측 Digital Twin과 ROS 2 제어 인터페이스를 통합하고, 실차 RC 매핑과 Nav2 목표 주행 및 지도 기반 근사 World 주행을 수행하였다. 조향 정량 성능, 통신 연속성 및 SLAM 폐루프 기준은 남은 검증 과제이다.

## 2. Implementation

### Electrical & Firmware

| 실제 기여                              | 담당                   |
| -------------------------------------- | ---------------------- |
| Teensy DBW 회로 구성, 센서 구동 펌웨어 | 황욱조                 |
| 모터 제어 회로 구성                    | 이환수                 |
| 센서 회로 구성                         | 이환수, 류승지, 이용수 |
| E-stop 릴레이 회로 구성                | 류승지, 이용수         |
| 센서 납땜                              | 이환수, 류승지         |
| Camera/LiDAR 드라이버                  | 김현준                 |

Teensy 4.1은 5 ms(200 Hz) 제어 루프와 micro-ROS를 통해 명령 및 상태를 처리한다. MDDS30의 두 채널은 조향과 후륜 구동을 담당한다. Pololu #2806 신호 MUX는 CH5에 따라 RC 신호를 선택하며, K1–K4 릴레이는 코일 OFF 시 순정 ECU에 모터를 연결한다. E-stop은 K0를 통해 트랙션 전원을 차단한다. 로직 팩(12.8 V LiFePO₄)과 트랙션 팩(12 V)은 분리하고 MDDS30 B−에 스타 접지를 구성하였다. 회로도에는 F1 25 A, F2 5 A, 조향 분기 F3 5 A를 적용하였다. F3 실물 및 정격 확인은 남은 안전 점검 항목이다.

- AS5600: I²C 0x36, 12-bit 절대각. 기존 설계이며 최신 조향 피드백에서는 대체됨.
- DRV5013 두 개: 후륜 자석 18개, 설계상 36 counts/rev. 전진 카운트 감소에 맞춰 방향 반전.
- BNO085: Wire1, `/imu/data` 발행. 12/19 반시계 회전에서 yaw와 gyro z가 증가하여 REP-103의 회전 부호와 일치하였다. 전체 축 및 절대 정확도 검증은 미완료이다.
- 5 m 수동 전진 시험 유효 측정 2회에서 각각 −279 counts. 거리 환산 계수 `5/279 = 0.017921 m/count` (무부하 반지름과 36 counts/rev로 계산한 0.017017 m/count보다 약 5.3% 큼)를 `vehicle_config.hpp`에 반영. 보정 이후의 거리 및 속도 추정 정확도는 독립 주행 시험을 통해 검증할 필요가 있다.

차량 3의 [펌웨어 설정](../../../firmware/vehicle/src/vehicle_config.hpp)은 외부 effort 모드(`angleAlwaysOk=true`, `effortCommand=true`), 조향 polarity −1, 구동 polarity +1을 사용한다. 기준 코드의 구동 속도 제한 설정은 0.6 m/s이다. 전환 시험에서 순정 −36~−68 counts/s, DBW +48~+80 counts/s가 기록되었으며 릴레이 전환과 E-stop을 시연하였다(발표 9, 11쪽). 외부 effort 모드는 MCU의 각도 기반 보호를 우회하며 수동 RC 경로에는 호스트 카메라 보호가 적용되지 않는다.

12/21 후속 펌웨어 수정(`dd80859`에 포함)에서는 엔코더 속도 측정 분해능(80 ms 구간당 1 count, 약 0.224 m/s)으로 인한 반복 제동을 완화하기 위해 구동 속도 제한 설정을 0.6 m/s에서 0.75 m/s로, 최대 구동 PWM effort를 180 μs에서 110 μs로 변경하였다. 제한값 이상에서 한 속도 측정 간격 미만의 초과 구간은 출력을 완화하고, 한 간격 이상 초과하면 중립 출력을 적용한다. 구동 출력 완화 및 과속 시 중립 전환에 대한 호스트 회귀 테스트를 추가하고 통과하였다. `dd80859`에서 GitHub Actions CI와 동일한 컴파일 옵션으로 컴파일 및 실행하였으며 각각 종료 코드 0을 기록하였다. 시험용 설정은 0.6 m/s 및 180 μs이며, 최신 차량 설정에서의 정량적 실차 성능 및 최종 업로드 버전은 미확인이다. 기존 시험 결과는 이전 기준 코드(`c7949cc`) 및 각 시험 당시의 기록으로 유지한다.

[보정 로더](../../../firmware/vehicle/src/calibration_loader.cpp)와 [보정 적용 도구](../../../scripts/apply_vehicle_calibration.py)는 조향 보정값의 EEPROM 저장 및 적용을 지원한다. version 1의 `actuationApproved`는 false이며 구동 승인은 별도 안전 절차를 따른다. 제어 상태기계는 [control.cpp](../../../firmware/vehicle/src/control.cpp), 전장 및 펌웨어 구성은 [전장 기록](../../build/03-electrical.md)과 [펌웨어 기록](../../build/04-firmware.md)에 정리하였다.

### Chassis & Measurement

차체 측정은 이환수, 센서 마운트 설계·장착은 김현준이 담당하였다. 전장 및 센서 측정·디버깅은 E 담당자들과 협업하였다.

| 항목                  | 값                                               | 측정/한계                                         |
| --------------------- | ------------------------------------------------ | ------------------------------------------------- |
| 휠베이스              | 0.535 m                                          | 앞뒤 바퀴 중심 거리                               |
| 뒤축 윤거             | 0.442 m                                          | 앞축 윤거 미측정, 모델에서 뒤축 값 재사용         |
| 바퀴 반지름 / 폭      | 0.0975 / 0.06 m                                  | 무부하 치수, 부하 반지름 미측정                   |
| 차체 길이 / 폭 / 높이 | 0.92 / 0.46 / 0.30 m                             | 마스트 제외                                       |
| 최대 바퀴 조향각      | 안쪽 20°, 바깥 15° (최종 발표에서 채택한 측정값) | 한 방향 기록; YAML의 18°와 불일치하여 재측정 필요 |
| 최소 회전 반경        | 1.955 m                                          | 뒤축 중심 기록, 재측정 필요                       |

`base_link`는 뒤축 중심 지면이며 +X 전방, +Y 좌측, +Z 상방이다. LiDAR는 앞 보닛 2단 마운트, D455는 후방 아치에 장착하였다.

| 센서   | 위치 (x, y, z), m       | 회전 및 한계                                                      |
| ------ | ----------------------- | ----------------------------------------------------------------- |
| D455   | (−0.060, 0, 0.488)      | pitch 19°, roll 미반영                                            |
| LiDAR  | (0.585, 0, 0.392)       | yaw 180° (최신 YAML)                                              |
| BNO085 | (0.285, +0.070, 0.1525) | YAML은 사진 기반 정렬, 반시계 회전 부호 확인; 전체 축 검증 미완료 |

LiDAR yaw는 기존 0°에서 180°로 수정하였다. D455 영상(1280×720)에서 DICT_4X4_50 ID 1, 80 mm 마커를 검출하고 solvePnP로 자세를 추정한다. 초기 핸들각 시험 결과는 §3에 정리하였다.

실측 치수와 센서 배치는 각각 [차량 설정](../../../ros2_ws/src/mitt_description/config/vehicles/vehicle3.yaml)과 [센서 설정](../../../ros2_ws/src/mitt_description/config/vehicles/vehicle3_sensors.yaml)에 반영하였다.

### Simulation & Validation

김현준이 실측 치수 Twin, 기능 테스트 및 CI, Twin–실차 비교를 담당하였다. 차량 YAML을 URDF, 컨트롤러 및 Nav2 설정에 공통 적용하였다. Nav2 계획 반경은 실차 기록 1.955 m에 5% 여유를 적용한 값(계산 2.05275 m, 발표 표기 2.06 m)을 사용하며 실제 실행값은 미확인이다. 기능 테스트는 YAML과 생성된 설정의 일치 및 하드웨어 브리지 변환을 검사한다. [CI 워크플로](../../../.github/workflows/workspace.yml)와 [시뮬레이션 launch](../../../ros2_ws/src/mitt_bringup/launch/sim.launch.py)를 구성하였다. 회전 시험 및 근사 시험 공간 주행 결과는 §3에 정리하였다.

### Software & Autonomy

W 트랙은 전원이 공동 수행하였다. 팀은 차량 펌웨어, mitt_hardware, mitt_perception, 기능 테스트와 CAD를 구현·확장하였다. 기존 수업 코드의 Ackermann controller odometry, EKF, SLAM, Nav2를 활용하고 실차 `mitt_hardware`와 센서 인터페이스를 통합하였다.

```text
F710 / Nav2 → twist_mux → Ackermann controller → mitt_hardware
  → /mitt/dbw/command → marker_steering → /mitt/dbw/effort_command
  → micro-ROS Agent → Teensy → MDDS30 → Motors
D455 → aruco_detector → /aruco/pose → marker_steering
Teensy → /mitt/dbw/teensy_status → marker_steering
  → /mitt/dbw/status → mitt_hardware → Odometry → EKF
IMU → EKF; LiDAR → SLAM / localization / costmap → Nav2
```

실차 플러그인 [mitt_hardware](../../../ros2_ws/src/mitt_hardware/src/mitt_system.cpp)는 [Bridge](../../../ros2_ws/src/mitt_hardware/src/bridge.cpp)에서 좌우 조향 명령을 역 Ackermann 관계 `tan(δ)=2 tan(δL) tan(δR)/(tan(δL)+tan(δR))`로 중앙각으로 환산하고, 후륜 각속도 평균과 바퀴 반지름으로 속도를 계산한다. 상태 변환은 공유 엔코더와 중앙각을 이용한 기구학적 추정이다. 상태 timeout 시 보고 속도는 0이 되지만 명령 발행은 계속되므로 물리적 정지는 별도의 보호 경로에 의존한다.

[marker_steering](../../../ros2_ws/src/mitt_control/scripts/marker_steering.py)은 TF 및 중앙 보정 후 상대 회전 `R_rel = R_base_marker × R_base_centerᵀ`의 yaw에 ratio를 곱하여 조향각을 추정한다. [제어 설정](../../../ros2_ws/src/mitt_control/config/marker_steering.yaml)은 50 Hz, Kp=4, Ki=Kd=0, deadband 약 1°, 목표각 ±0.30 rad, ratio=1.0이다. 카메라 timeout 0.30 s에서는 effort와 speed를 0으로 발행하며, 명령 timeout 0.50 s에서는 발행을 중단하여 MCU timeout에 맡긴다. StallGuard는 effort 0.3 이상에서 1.5 s 동안 각도 변화가 0.026 rad 미만이면 해당 방향 effort를 제한하고 1 s 후 재시도한다. 구동 전원 차단 기능은 아니다. MCU 상태 수신 시 카메라 각도를 결합하여 `/mitt/dbw/status`를 발행한다. MCU 상태와 IMU의 설정 주기는 각각 약 60 Hz와 100 Hz이다.

[EKF](../../../ros2_ws/src/mitt_localization/config/ekf_indoor.yaml)는 50 Hz, 2D 모드에서 wheel vx/vy와 IMU yaw rate를 융합한다. wheel yaw rate와 IMU 절대 yaw는 제외하였다. EKF는 odom→base_link, SLAM 또는 AMCL은 map→odom을 담당한다. [LiDAR 보정 노드](../../../ros2_ws/src/mitt_bringup/scripts/scan_range_fix.py)는 거리 범위 0.15–12.0 m 보정, 고정 각도 격자 재표본화 및 차체 내부 반사점 제거를 수행하며 [실차 launch](../../../ros2_ws/src/mitt_bringup/launch/real.launch.py)에 통합하였다.

경로 계획에는 기존 Nav2 SmacPlannerHybrid(Hybrid-A\*, Reeds–Shepp)를, 경로 추종에는 Regulated Pure Pursuit를 사용하였다. 전진·후진 경로와 차량의 기구학적 제약을 고려하며, 저장 지도 기반 위치 추정에는 AMCL을 사용하였다. F710 teleop은 LB deadman과 twist_mux의 조이스틱 우선순위를 이용한다. 팀의 개발 범위는 기존 알고리즘의 실차 통합과 차량별 설정 및 센서 처리 개선이다.

## 3. Results

소프트웨어 Acceptance Gate 9개에 대한 최종 결과는 다음과 같다. 최종 주행 분석과 이전 시험 결과를 시험 조건별로 구분하여 정리하였다.

| Gate                              | Target                                          | Measured                                                                                                                                                                                 | Trials                                     | Procedure and conditions                                                                 | Raw data                                                                                                                                                                                                                                                                                                                                                                                           |
| --------------------------------- | ----------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------ | ---------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| G1. `colcon build && colcon test` | clean, non-linter tests                         | 부분 검증: geometry 24 pass/1 skip, bridge 5 pass 기록, 린터 62개 실패; 12/21 headless teleop 4/4 PASS. 최신 커밋 기준 전체 빌드 및 비린터 테스트 검증 미완료                            | headless 1회, 4단계; 전체 실행 횟수 미기록 | 합성 Joy 입력, Gazebo headless, `67b2868`; 기존 기능 테스트와 별도                       | [drive_check.json](../../build/evidence/vehicle3/gate5_launch_parity/20261221-005244_sim/drive_check.json), [CI](../../../.github/workflows/workspace.yml); 전체 테스트 로그 없음                                                                                                                                                                                                                  |
| G2. `/mitt/dbw/status` rate       | ≥50 Hz                                          | **미달:** bag 평균 42.8–60.0 Hz; 저녁 Nav2 bag 42.8 Hz                                                                                                                                   | 12/19 8초 시험 및 주행 rosbag              | 메시지 발행 간격 분석                                                                    | [IMU 보고서](../../build/evidence/vehicle3/2026-12-19-imu-check.md), 발표 36쪽                                                                                                                                                                                                                                                                                                                     |
| G3. USB session dropouts          | 0 over ≥30 min                                  | 정식 미측정; 250 ms 초과 상태 공백 8회(약 0.9–14초)                                                                                                                                      | 30분 정식 시험 기록 없음                   | 12/20 Nav2 bag의 메시지 간격 분석; 물리 USB 연결 해제 횟수와 동일하지 않음               | 팀 실험 요약; bag 및 Agent 로그 없음                                                                                                                                                                                                                                                                                                                                                               |
| G4. Joystick to wheel latency     | ≤100 ms p95                                     | 미측정: 기존 bag에 /joy 및 명령 토픽 누락                                                                                                                                                | 미기록                                     | 입력 시각과 실제 바퀴 응답 시각 비교 자료 부족                                           | 팀 실험 요약                                                                                                                                                                                                                                                                                                                                                                                       |
| G5. Same launch, sim and hardware | plugin only                                     | 팀 비교 PASS 8/8: 컨트롤러 2개 active, 인터페이스 18행, 컴포넌트 8행, 파라미터 및 URDF 일치(환경별 허용 차이 제외). 실차 전용 노드를 허용한 팀 판정이며 엄격한 plugin-only 충족은 미확정 | sim/real 각 1회 실행 상태 기록             | 12/21, `67b2868`, sim headless/domain 미설정(기본 0), 실차 domain 13/바퀴 띄움/주행 없음 | [compare.md](../../build/evidence/vehicle3/gate5_launch_parity/20261221-005406_real/compare.md), [compare.json](../../build/evidence/vehicle3/gate5_launch_parity/20261221-005406_real/compare.json), [sim 기록](../../build/evidence/vehicle3/gate5_launch_parity/20261221-005244_sim/summary.md), [real 기록](../../build/evidence/vehicle3/gate5_launch_parity/20261221-005406_real/summary.md) |
| G6. Twin vs vehicle               | 조향 범위·속도 한계·휠베이스·명령 지연 10% 이내 | **미달(15° 기준), 전체 검증 미완료:** 휠베이스 0%(모델 입력 일치), 안쪽 +9.5%, 바깥 +12% (YAML 18° 기준 −6.7%); 조향 속도 및 지연 미측정. 추가 회전반경 −20.2%                           | 좌우 각 1바퀴                              | Gazebo 0.5 m/s, ±19°; 실차 반경 1.955 m                                                  | 발표 29, 36쪽; [차량 YAML](../../../ros2_ws/src/mitt_description/config/vehicles/vehicle3.yaml)에는 바깥 18° 기록                                                                                                                                                                                                                                                                                  |
| G7. Odometry drift, 20 m straight | ≤2%                                             | 미측정: 독립 20 m 기준 거리 시험 기록 없음                                                                                                                                               | 미기록                                     | 5 m 엔코더 보정은 독립 odometry 검증이 아님                                              | vehicle_config.hpp, 팀 실험 요약                                                                                                                                                                                                                                                                                                                                                                   |
| G8. Heading after 20 m figure-8   | ≤5°                                             | 미측정: 닫힌 8자 경로와 외부 방향 기준 시험 기록 없음. 별도 약 4분 루프 IMU heading 오차 1.4–1.6°는 참고값(이전 발표의 별도 루프 분석)                                                   | 미기록                                     | 시작·종료 heading 비교 자료 부족                                                         | 팀 실험 요약                                                                                                                                                                                                                                                                                                                                                                                       |
| G9. SLAM loop                     | ≥30 m, 벽 오차 ≤10 cm, 무수정 Nav2 로드         | **미달:** 54.5 m, 종료점–출발점 18.3 m, 벽 오차 2–47 cm                                                                                                                                  | 최종 발표 매핑 기록 1회                    | RC로 복도 편도 및 끝방 회전, 폐루프 미형성; 저장 지도 Nav2 사용                          | 발표 36, 39–42쪽; [지도 파일](../../../ros2_ws/src/mitt_navigation/maps/)                                                                                                                                                                                                                                                                                                                          |

G5는 조건부 통과, G1은 부분 검증, G2·G6·G9는 기준 미달이며 G3·G4·G7·G8은 정식 미측정이다. G5 전용 검증 스크립트를 구현했으나 독립 `mitt_bench` 패키지 및 공식 측정 기록 시트의 완성은 남은 산출물이다.

### G5 execution parity and headless teleop

12/21 00:52–00:54 KST, `67b2868` 개발 환경(미추적 파일 포함)에서 sim과 실차 실행 상태를 각각 수집하였다. 컨트롤러, 인터페이스, 컴포넌트, 파라미터 28개, 설정 파일, URDF 및 노드 구성을 비교하여 8/8 PASS를 기록하였다. 실차 전용 노드는 허용 목록으로 분류하였으므로 G5는 상위 인터페이스 일치에 대한 조건부 통과이다. 실행 환경은 [sim env](../../build/evidence/vehicle3/gate5_launch_parity/20261221-005244_sim/env.txt), [real env](../../build/evidence/vehicle3/gate5_launch_parity/20261221-005406_real/env.txt)에 기록하였다.

| Headless teleop 단계     | 시간 | 오도메트리 직선 변위 | 결과                   |
| ------------------------ | ---: | -------------------: | ---------------------- |
| Deadman 해제, stick 중립 |  2 s |               약 0 m | PASS                   |
| LB + 전진                |  3 s |              1.495 m | 최종 0.5 m/s, PASS     |
| LB + 전진 + 좌측 조향    |  3 s |              1.431 m | 방향 변화 55.78°, PASS |
| 전진 입력 중 LB 해제     |  3 s |              0.005 m | 최종 약 0 m/s, PASS    |

합성 Joy 입력(약 20 Hz)과 `/ackermann_steering_controller/odometry`에 기반한 1회 시험이다. 이동 거리는 각 단계 시작·종료 위치의 직선 변위이며 곡선 경로 길이 또는 Gazebo ground truth가 아니다. 판정 기준은 정지 변위 <0.05 m, 전진 변위 >0.2 m, 회전 절댓값 >5°, LB 해제 단계 종료 속도 절댓값 <0.05 m/s이다. 실제 F710 지연(G4), 실차 정지 거리 또는 RC 회수 시험으로 대체하지 않는다. 시험 결과는 [drive_check.json](../../build/evidence/vehicle3/gate5_launch_parity/20261221-005244_sim/drive_check.json), [비교 결과](../../build/evidence/vehicle3/gate5_launch_parity/20261221-005406_real/compare.md)에 기록하였다.

### Additional measured results

| 항목                 | 결과                                                                                               | 조건                                                                                                                                   |
| -------------------- | -------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------- |
| 엔코더 보정          | 5 m / −279 counts, 0.017921 m/count                                                                | 수동 전진 시험 2회                                                                                                                     |
| ArUco 검출 및 핸들각 | 159/159 frames, 약 10 Hz; 좌 −18.0° ±0.5°(23프레임), 우 +19.9° ±0.8°(29프레임), 극값 −19.4°/+21.4° | 초기 16초, 좌우 2회; 실제 바퀴각과 별개                                                                                                |
| IMU                  | 100.2 Hz                                                                                           | 12/19 8초 시험, [시험 기록](../../build/evidence/vehicle3/2026-12-19-imu-check.md)                                                     |
| IMU 회전             | yaw 193.0°, gyro 적분 191.3°                                                                       | 반시계 수동 회전, 외부 각도 기준 없음                                                                                                  |
| DBW 상태 결합        | MCU NaN, 결합 조향각 0.023163 rad                                                                  | 정지 실차, 서로 다른 시각의 메시지; [상태 기록](../../build/evidence/vehicle3/gate5_launch_parity/20261221-005406_real/dbw_status.txt) |

### Test-space World and simulation driving

실차 SLAM 지도의 벽을 직선으로 근사하여 Gazebo World를 구성하였다. 복도 길이 13.80 m, 폭 2.25–3.00 m, 옆 통로 폭 2.45 m, 끝방 7.10 × 8.40 m이며 높이 2.0 m, 두께 0.15 m의 벽 31개를 사용하였다. 관측되지 않은 구역은 임시 벽으로 닫았다. 지도와 모델 벽 사이 거리의 중앙값/90백분위는 복도 4.1/11.2 cm, 끝방 8.3/26.2 cm였다.

| 시험 항목                         | 결과                           |
| --------------------------------- | ------------------------------ |
| 출발 자세 scan 주기               | 7.7 Hz (실시간 배율 약 0.77)   |
| scan–지도 거리 중앙값/90백분위    | sim 2.7/21 cm, 실차 3.1/9.3 cm |
| 임시 벽에 반사된 sim scan         | 32%                            |
| 합성 Joy 주행                     | 42.5 m, 108 s, 평균 0.39 m/s   |
| 벽 최소 거리                      | 0.30 m, 충돌 없음              |
| Wheel odometry 거리               | 42.7 m, 발표 집계 +0.46%       |
| 종료점 odometry–ground truth 차이 | 위치 0.72 m, heading +2.1°     |

지도 기반 근사 환경에서 복도와 끝방을 주행하고 출발 구역으로 복귀하였다. 임시 벽과 원본 지도 오차 때문에 실제 공간과 완전히 동일한 환경은 아니다. 이 시험은 실차 G7/G8 또는 SLAM loop closure 시험을 대체하지 않는다. 시험 결과는 최종 발표 30–32쪽에 정리하였다. World 파일과 주행 스크립트는 기준 Fork에 포함되지 않아 해당 환경의 재현에는 별도 파일이 필요하다.

### Real-vehicle mapping and Nav2

RC 매핑은 424 s 동안 54.5 m를 주행하였으며 이동 중 평균 0.19 m/s, 최대 0.37 m/s였다. 지도 크기는 27.3 × 11.55 m, 해상도 0.05 m이다. 종료점은 출발점에서 18.3 m 떨어져 있어 폐루프 기준을 충족하지 못하였다. 최종 주행 궤적 분석에서는 54.5 m로 집계되었으며, 이전 실험 요약의 46.8 m 왕복 기록과 분석 구간 및 산출 기준의 일치 여부는 확인하지 못하였다.

| 목표 | 종료 거리 | 소요 시간 | 특이사항          |
| ---- | --------: | --------: | ----------------- |
| 1    |    0.43 m |    19.4 s | 위치 기준 도달    |
| 2    |    0.28 m |    17.6 s | 위치 기준 도달    |
| 3    |    0.50 m |    27.0 s | 위치 기준 도달    |
| 4    |    0.28 m |    68.2 s | 중간 수동 RC 개입 |
| 5    |    0.51 m |    84.5 s | 방향 −31° 기록    |

목표는 `/plan` 끝점, 차량 위치는 AMCL 추정값으로 평가하였다. 위치 허용오차 0.6 m 기준 5/5 도달하였으며 목표 4에는 수동 개입이 있었다. 방향 허용오차는 0.6 rad이고 전체 목표의 방향 및 Nav2 action 종료 상태는 별도 기록이 필요하다. 모드별 시간은 AUTO 359.5 s, RC 38.7 s, ESTOP 43.5 s(합계 441.7 s), 전환 14회였다. 최종 발표 분석에서 DBW 끊김과 위치 재설정은 각각 0회로 집계되었다. 이는 이전 메시지 공백 8회 집계와 정의 또는 분석 구간이 다를 수 있으며 30분 USB 시험을 대체하지 않는다.

최종 위치 판정의 분석 결과는 발표 39–42쪽에 제시하였다. 초기 [실험 요약](../remaining_gates.md)에서는 목표 도달 0/5, 최단 접근 1.16 m로 집계되었다. 두 집계의 분석 구간과 판정 기준은 추가 확인이 필요하다.

### Hardware and safety gates

기준: [DBW 수치 계약](../../design/dbw.md#12-numeric-interface-contract), [안전 기준](../../design/safety.md), [조향 시험](../../build/04-firmware.md).

| Gate                              | Target                                                           | Result / evidence                                                                           |
| --------------------------------- | ---------------------------------------------------------------- | ------------------------------------------------------------------------------------------- |
| Steering steady-state / RMS       | ≤1° / ≤1.5°                                                      | 미측정; 독립 실제 바퀴각 기준 부족                                                          |
| 10° step / overshoot              | 90% 도달 ≤400 ms / ≤15%                                          | 미측정; step 응답 원자료 없음                                                               |
| Steering loop                     | ≥200 Hz                                                          | MCU 루프 200 Hz 설정, 대체 호스트 50 Hz 설정 및 초기 카메라 약 10 Hz; 기존 조향 요구 미충족 |
| Two override layers               | RC 회수 ≤200 ms 및 MCU 장애 시 하드웨어 회수                     | 논리 테스트와 기존 부분 시연 기록; 최신 통합 시험 및 시간 측정 없음                         |
| E-stop / failsafe                 | 트랙션 차단 ≤200 ms, 10/10회, 노트북 OFF에서도 동작              | 기존 부분 시연 기록; 차단 시간·반복 성공률 및 최신 전체 시험 항목 미확인                    |
| 조향 범위 / 명령 주기             | 바퀴 ±22.5°, 명령 ≥50 Hz                                         | 호스트 중앙각 ±17.2° 및 50 Hz 설정; 실제 바퀴 범위와 명령 주기 미측정                       |
| 명령 상실 / PWM frame             | 500 ms 초과 안전 정지, Stage 1 frame rate 측정 및 신호 상실 정지 | timeout 구현 및 PWM 설정은 존재; 실제 정지·중립 동작과 frame rate 미검증                    |
| 조향 backlash / drift / 외란 복귀 | 양방향 접근 차이 기록, 30분 drift ≤0.5°, 목표각 복귀             | 정량 시험 기록 없음                                                                         |
| Bring-up Stage 0–5                | 순차 통과                                                        | 연속 통과 단계와 날짜 미확인                                                                |
| Chassis V1–V3                     | stall current, sensor shaft travel, shaft diameter               | V2 일부 기록, V1/V3 미기록                                                                  |

최종 시연은 공식 안전 단계 승인 범위에서 수행한다. Stage 5 통과 기록이 없는 경우 스탠드 시연으로 제한한다. MCU 정지 시 릴레이가 STOCK으로 복귀할 수 있어 Pololu 신호 선택만으로 실제 모터의 DBW 제어권이 유지된다고 단정할 수 없다. [안전 기준](../../design/safety.md).

### Merge ladder and integration results

각 Merge의 예정일과 학기 말까지 수행한 통합 시험을 정리하였다. 후속 시험은 예정일 당시의 시연과 구분하였다.

| Merge                     | Date  | Shown / subsequent evidence                                                           | Not shown, and why                                                         |
| ------------------------- | ----- | ------------------------------------------------------------------------------------- | -------------------------------------------------------------------------- |
| 1 — Electrical + Chassis  | 11/23 | 전장 제작, 릴레이 부분 시연 기록, 후속 엔코더 보정 및 IMU 시험                        | AS5600 신뢰성 및 폐루프 정량 검증 미완료                                   |
| 2 — Simulation + Software | 11/30 | 실측 Twin, 기능 테스트 및 회전 비교, 후속 headless 4/4 PASS 및 근사 World 42.5 m 주행 | 동적 10% 비교 일부 미달, 속도·지연 미측정                                  |
| 3 — ADR-SW4               | 12/07 | 실차 플러그인, 후속 12/19–20 DBW 통신 측정 및 12/21 G5 비교 8/8 PASS                  | 당시 시연 증거 및 RC 회수 시간 검증 부족; 엄격한 plugin-only 해석의 한계   |
| 4 — full integration      | 12/14 | 후속 12/20 SLAM 지도 생성 및 Nav2 5회 시험                                            | 정식 폐루프 미달, 최종 분석 위치 도달 5/5 (RC 개입 포함), 안전 단계 미확인 |

전체 통합 단계까지 개발 및 시험을 진행하였다. 각 단계의 미달 항목은 조향 성능, 동적 모델 검증, 안전 회수 및 지도 정확도에 집중되었다.

## 4. Failure analysis

### AS5600 steering feedback was inconsistent

- **Observed:** 조향 위치에 따라 RAW 값이 일관되게 변화하지 않았고 자기장 이상이 반복되었다. 기존 조향 폐루프를 신뢰할 수 없었다.
- **Subsystem:** C — 킹핀 자석·센서 마운트, E — AS5600 읽기 및 조향 피드백.
- **Evidence:** 12/19 누적 로그 18,601행 중 NO MAGNET 1,065(5.7%), TOO WEAK 14,928(80.3%), 기타 2,608(14.0%). 자기장 이상 두 분류 합계 15,993행(86.0%). AGC 128 및 STATUS 0x33/0x37 관측. 12/14–19의 26개 비교 구간에서 RAW 범위가 변화하였다. 예: 3278–3396, 3188–3449, 3477–3758. 12/19 위치별 RAW는 왼쪽 3460, 중앙 3556, 오른쪽 3524(+96, −32)로 단조성이 성립하지 않았다. 26개 구간은 독립 반복 시험이 아니며, 일부 구간은 기존 추출 기준(변화폭 100–650 counts)과 불일치해 반복성 평가에 사용하지 않았다. AGC 128은 기존 집계에서 16,502행이었다. 자석 Ø4.04×1.63 mm, Br 1.2 T 가정의 자기장 모델은 약 0.7–2.1 mm의 유효 간격을 추정하였다. 실제 간격·진동은 측정하지 않았으므로 작은 자석, 체결 오차, 진동은 추정 원인이다.
- **Change:** D455 + ArUco로 피드백을 변경하고 TF 및 중앙 보정, 호스트 PID 50 Hz, 외부 effort 인터페이스와 상태 결합을 구현하였다.
- **Outcome:** 대체 제어 코드 구현. 초기 마커 검출 159/159 프레임 기록은 있으나 최신 실차 조향 추종·안전 성능은 미검증이다. 12/21 정지 상태에서 결합 조향각 0.023163 rad를 확인했으나 정확도 시험은 아니다. 실제 바퀴각 기준 보정과 마커 손실·timeout 안전 시험은 미완료이다.

누적 로그의 정량 분석은 이전 팀 발표자료 53쪽 및 팀 내부 분석 기록을 참고하였다. 최종 발표 45–46쪽은 장착 구조와 자기장 모델을 설명한다. 원본 누적 로그는 기준 저장소에 포함되지 않았다. 대체 제어 설정은 [vehicle_config.hpp](../../../firmware/vehicle/src/vehicle_config.hpp)에 반영하였다.

### LiDAR driver and sensor geometry

- **Observed:** `range_max=0.0`, angle compensation 사용 시 드라이버 종료(`std::bad_array_new_length`), 스캔 길이 306–311개 변화로 지도 갱신 중단, LiDAR yaw 설정 불일치가 발생하였다.
- **Subsystem:** LiDAR driver, scan preprocessing, TF.
- **Evidence:** [README](../../../ros2_ws/README.md)와 [scan_range_fix.py](../../../ros2_ws/src/mitt_bringup/scripts/scan_range_fix.py)에 firmware 1.20 및 rplidar_ros 2.1.4의 오류와 스캔 크기 문제가 기록되어 있다. 장비 모델은 코드 A1M8과 발표 A2로 기록이 다르다. 이전 오프라인 분석에서는 yaw 0° 적용 시 heading −131°, 위치 19 m 오차가 보고되었다(원본 bag 미포함).
- **Change:** angle compensation을 끄고 거리 범위 보정, 고정 각도 격자 재표본화(빈 구간 +inf), footprint 마스킹 및 yaw 180° 설정을 적용하였다.
- **Outcome:** basement 계열 지도 10종을 저장하였다. 개별 수정의 정량적 효과와 좌표계 변경 후 독립 재주행 검증은 남아 있다.

### Digital Twin turned with a smaller radius than the vehicle record

- **Observed:** 실차 기록 1.955 m 대비 Gazebo 1.561 m(−20.2%); 안쪽 바퀴 +9.5%, 바깥 +12%(실차 20°/15°, Twin 21.9°/16.8°).
- **Subsystem:** C/S — 차량 기구학 파라미터 및 조향각 변환.
- **Evidence:** 휠베이스 0.535 m, 중앙 조향각 19° 가정에서 이론 반경 `L/tan(19°)=1.554 m`로 Gazebo와 약 0.5% 차이. 핸들 마커각을 중앙 조향각으로 가정했고 앞축 윤거 대신 뒤축 값을 사용하였다. 실차 반경은 재측정이 필요한 기록이다.
- **Change:** 비교 및 원인 후보 분석까지 수행. 앞축 윤거, 좌우 회전 반경 및 핸들–바퀴각 관계의 재측정과 보정은 미완료이다.
- **Outcome:** 모델링 오차 미해결. 실제 수정 및 재실험 결과 없음. 바깥 조향각은 15°와 18°의 두 기록이 존재하므로 재측정이 필요하다. 회전 반경은 추가 비교 지표이며 공식 4개 Twin 지표 전체의 통과를 의미하지 않는다.

비교 결과는 최종 발표 29, 36쪽과 차량 YAML에 정리하였다. 원본 궤적 및 측정 로그는 기준 Fork에 포함되지 않았다.

### ROS2 lint failures remained in the full test suite

- **Observed:** 전체 colcon test에 62개 실패가 기록됨.
- **Subsystem:** S/W — ROS2 CI 및 코드 스타일 검사.
- **Evidence:** 이전 발표 자료의 수정 전 153개 및 수정 후 163개 중 각각 62개 실패, 팀 실험 요약의 이전 125개 중 62개 실패 기록. Geometry는 16 pass/1 skip에서 24 pass/1 skip으로 증가했고 bridge는 5 pass 유지로 보고되었다. 서로 다른 집계이며 전체 원본 로그가 없어 동일 시험으로 합산하지 않는다.
- **Change:** 기능 테스트를 CI에서 분리하여 검사.
- **Outcome:** 이전 호스트 검증 기록에서는 marker_steering_core 15개 및 calibration 적용 스크립트 5개, 총 20개 Python 테스트가 통과하였다. C++ vehicle control 회귀 테스트와 bench 테스트 실행 파일 4개도 정상 종료하였다. 이는 호스트에서의 순수 로직 검증이다. ROS 전체 빌드나 하드웨어 시험은 아니다. 기능 테스트 통과 기록은 있으나 린터 실패는 미해결. 최신 전체 테스트 로그는 미확인이다.

### Steering stall guard tripped during ordinary ground steering

- **Observed:** 바닥에서 느린 조향이 기존 0.5초/2° 걸림 조건에 걸렸다. RC 직접 경로와 MCU 경유 경로의 방향 불일치도 기록되었다.
- **Subsystem:** host steering control / firmware manual control.
- **Evidence:** [marker_steering.yaml](../../../ros2_ws/src/mitt_control/config/marker_steering.yaml), [control.cpp](../../../firmware/vehicle/src/control.cpp).
- **Change:** Kp 2→4, stall timeout 0.5→1.5초, movement 2→1.5°로 변경하고 RC polarity 처리를 수정하였다.
- **Outcome:** 제어 설정과 RC 방향 처리를 수정하였다. 정량 응답 및 보호 성능 시험은 미완료이다. 걸림 감지 시 조향 effort만 제한하고 구동은 계속될 수 있으므로 안전 정지와 동일하지 않다.

### DBW status gaps interrupted continuous feedback

- **Observed:** 12/20 bag에서 250 ms 초과 공백 8회, 약 0.9–14초 공백이 보고되었다.
- **Subsystem:** micro-ROS / USB serial / 상태 전달 경로.
- **Evidence:** [팀 실험 요약](../remaining_gates.md) G2/G3. 물리 USB 로그는 없음.
- **Change:** 오래된 상태 데이터 처리 및 timeout 경로가 코드에 존재한다. USB 공백의 원인 제거는 미완료이다.
- **Outcome:** 상태 주기는 시험별 42.8–60 Hz였으며 30분 무중단 시험은 미완료이다. Teensy 재시작 또는 USB 재연결이 원인 후보이다.

### ArUco steering scale and localization error

- **Observed:** 12/20 주행 데이터 분석에서 ArUco 조향각은 IMU 기반 추정값 대비 약 1.45배, Wheel Odometry 회전량은 30–38% 과대 추정되었다.
- **Subsystem:** marker steering / Ackermann odometry / EKF.
- **Evidence:** 최종 발표 20쪽 및 이전 주행 분석. 별도 루프에서 IMU heading 오차 1.4–1.6°, SLAM heading 오차 8.7–11.6°로 보고되었다. IMU 기반 추정은 독립 바퀴각 참값이 아니며 원본 rosbag 및 분석 조건의 상세 기록은 미확인이다.
- **Change:** 상대 마커각에 곱하는 보정 후보 `1/1.45 ≈ 0.69`를 도출하였다. 최신 코드의 ratio는 1.0으로 유지된다. EKF에서 wheel yaw rate 및 IMU 절대 yaw를 제외하고 wheel vx/vy와 IMU yaw rate를 사용하도록 변경하였다.
- **Outcome:** 보정 후보 도출 및 EKF 설정 변경은 완료했으나 ratio 0.69의 적용·실차 재검증 및 독립 바퀴각 보정은 미완료이다. 별도 루프 결과는 공식 G8의 20 m figure-8 시험을 대체하지 않는다.

### SLAM map distortion and scan matching

- **Observed:** 긴 직선 복도에서 동일 벽이 중복 생성되거나 회전하는 지도 왜곡이 발생하였다.
- **Subsystem:** SLAM Toolbox scan matching / odometry.
- **Evidence:** 최종 발표 47–48쪽의 지도 비교 및 map→odom yaw 재처리 결과.

| 지도      | 관찰된 왜곡                                  | 최대 SLAM 방향 보정 |
| --------- | -------------------------------------------- | ------------------: |
| basement5 | 복도 벽 약 60 cm 중복                        |                8.4° |
| basement6 | 벽 사본 10–12° 회전                          |               22.6° |
| basement7 | 복도 두 벌 15–16° 차이                       |               26.2° |
| basement9 | 복도 직선화, 끝방 아래 벽 24–30 cm 중복 잔존 |                  0° |

- **Change:** 종방향 특징이 부족한 복도에서 발생하는 스캔 정합 불안정성을 개선하기 위해 거리 및 각도 편차에 대한 penalty 관련 파라미터를 조정하였다. 분산 관련 값을 낮추어 odometry에서 벗어난 후보에 대한 감점을 강화하고, 최소 penalty 값도 낮추었다. 변경 효과는 지도 왜곡과 map→odom 방향 보정량으로 평가하였다.

| Parameter                 | Before | After |
| ------------------------- | -----: | ----: |
| distance_variance_penalty |    0.5 |   0.1 |
| angle_variance_penalty    |    1.0 |  0.01 |
| minimum_angle_penalty     |    0.9 |   0.3 |
| minimum_distance_penalty  |    0.5 |   0.3 |

- **Outcome:** 지도 비교에서 복도 중복 및 회전 왜곡이 감소한 것으로 나타났다. 해당 지도를 사용한 Nav2 시험에서는 AMCL 추정 위치 기준 5개 목표점 모두 위치 허용오차 0.6 m 이내에 도달하였다(목표 4는 수동 RC 개입 포함). 방향 보정 0°는 실제 heading 오차 0°를 뜻하지 않으며 IMU 누적 오차와 끝방 벽 중복이 남았다. G9 폐루프 및 벽 오차 기준은 미달하였다.

변경한 파라미터는 [SLAM 설정](../../../ros2_ws/src/mitt_navigation/config/slam_toolbox.yaml)에 반영하였으며, 생성한 지도는 [지도 디렉터리](../../../ros2_ws/src/mitt_navigation/maps/)에 저장하였다.

### 종합 결과 및 향후 과제

실측 기반 Digital Twin과 ROS 2 제어 인터페이스를 구축하고, AS5600의 신뢰성 문제에 대응하여 카메라 기반 조향 제어를 구현하였다. Headless Teleop 4개 항목 및 Sim/Real 팀 비교 8개 항목을 충족하였으며, 지도 기반 근사 World에서 42.5 m의 시뮬레이션 주행을 수행하였다. 실차에서는 SLAM 지도 생성과 Nav2 목표점 주행을 수행하였고, AMCL 추정 위치 기준 5개 목표점이 위치 허용오차 이내에 도달하였다(목표 4는 수동 개입 포함).

향후 실제 바퀴각 기준의 조향 보정, 장시간 통신 안정성 및 안전 기능 검증, 독립적인 Odometry 시험과 SLAM 폐루프 검증, 무개입 Nav2 반복 주행을 통해 시스템의 정확성과 신뢰성을 개선할 필요가 있다.

## 5. Reproduction

기준은 팀 Fork의 `dd80859570d541477295ec421d5b07bc3f9279f3`이다. 상단 Fork 주소에서 해당 커밋을 checkout하여 실행한다. 실차 구동은 안전 Stage 순차 통과 및 감독하에서만 허용한다.

### Build and simulation

팀 Fork를 clone한 뒤 저장소 루트에서 실행한다. Ubuntu 22.04 / ROS 2 Humble / Gazebo Harmonic 환경과 README의 의존성이 필요하다.

```bash
git clone https://github.com/HJkim0726/mrider-team3.git
cd mrider-team3
git checkout dd80859570d541477295ec421d5b07bc3f9279f3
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

트랙션 전원을 분리한 상태에서 차량 3용 펌웨어를 빌드한다. 기준 Fork의 펌웨어 빌드 절차이다. 업로드 및 구동은 차량 펌웨어 버전과 안전 승인 확인 후 수행한다.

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

저장된 증거는 차량 없이 재비교할 수 있다. 비교 도구가 결과 파일을 다시 쓰므로 원본 보존을 위해 임시 복사본에서 실행한다. 저장소 루트에서 다음 명령을 실행한다.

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

기존 시험 환경은 ROS Humble, Gazebo Sim 8.15.0, gz_ros2_control 0.7.21이었다. Harmonic용 플러그인이 별도 workspace에 있으면 `GZ_ROS2_CONTROL_PREFIX`를 설정한다. 새 시험 결과와 기존 `67b2868`의 결과를 구분한다. 기존 실차 기록의 포트는 `/dev/ttyACM0`, LiDAR는 `/dev/mitt_lidar`였다. 장치 이름은 환경마다 달라질 수 있다.

### Mapping and navigation entry points

[SLAM 실행 스크립트](../../../ros2_ws/bringup/launch_slam_mapping.sh)는 ArUco, real bringup, teleop, SLAM 및 지도 저장을 통합한다. [Navigation 실행 스크립트](../../../ros2_ws/bringup/launch_navigation.sh)는 저장 지도, AMCL, EKF, Nav2를 연결하고 lifecycle 시작 실패 시 재시도한다. 아래 절차는 안전 단계 승인 후 수행한다.

```bash
MAP_NAME=vehicle3_validation BAG=1 bash ros2_ws/bringup/launch_slam_mapping.sh
# 별도 세션에서 기존 지도 기반 localization만 확인
MAP=basement9 NAV2=0 bash ros2_ws/bringup/launch_navigation.sh
# 안전 승인 및 초기 위치 확인 후 별도 세션에서 Nav2 실행
# MAP=basement9 NAV2=1 bash ros2_ws/bringup/launch_navigation.sh
```

아래 재현 예시에서는 저장소의 `basement9` 지도를 사용한다. RViz 2D Pose Estimate로 초기 위치 및 방향을 실제 위치와 맞추고 위치 추정이 안정된 뒤에만, 안전 승인하에서 Nav2를 실행한다. 12/20의 실제 시작 위치·방향 및 지도 파일 조합은 확인되지 않았다. 또한 지도 무수정 로드와 Nav2 목표 성공은 별도 검증 항목이다. 스크립트 기본 bag만으로 모든 Gate를 분석할 수 없으므로 [팀 실험 요약](../remaining_gates.md)의 확장 토픽 목록을 사용한다.

### External environment and device configuration

- Vehicle 3: `ROS_DOMAIN_ID=13`, Fast DDS, `GZ_VERSION=harmonic`. 기본 setup과 달리 최신 실차 스크립트 및 IMU 시험은 `ROS_LOCALHOST_ONLY=0`을 사용한다. 관련 프로세스 환경을 일치시키며, ROS_LOCALHOST_ONLY=0은 격리된 시험 네트워크에서만 사용한다.
- udev `/dev/mitt_dbw`, `/dev/mitt_lidar`, D455 USB 권한(최종 발표 51쪽의 `/dev/mitt_camera` 별칭은 실제 환경 확인 필요), dialout/input 권한 및 F710 장치 접근. Docker에서는 `/dev/input` 전달 및 input 그룹 권한을 확인한다.
- 중앙 보정 파일 `~/.ros/mitt_marker_steering_center.yaml`; 펌웨어 설정은 [platformio.ini](../../../firmware/vehicle/platformio.ini), 호스트 설정은 [marker_steering.yaml](../../../ros2_ws/src/mitt_control/config/marker_steering.yaml).
- 최종 업로드 커밋, 실제 OS 패키지 버전 및 중앙 보정 파일은 미확인이다. 외부 `misc/twin_docker`, `materials/slam_nav2/scripts/`와 원본 rosbag이 저장소에 없어 해당 과거 시험의 독립 재분석은 제한된다.

### Cross-track reproduction and environment constraints

재현 시 주요 환경 의존 요소는 장치 권한, ROS 환경 설정, 외부 중앙 보정 파일 및 주행 분석 데이터이다. 교차 트랙 clean-clone 시험 결과는 미기록 상태이다.

## AI assistance

ChatGPT 및 Codex를 코드 검토, 디버깅, 실험 데이터 분석·시각화 및 기술 문서 작성 보조에 활용하였다.
