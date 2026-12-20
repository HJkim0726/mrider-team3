# Gate 5 — 실차 쪽 기록 (20261221-005406)

- 실행: `ros2_ws/bringup/launch_gate5_real.sh` (커밋 9d044a7, 환경은 [env.txt](env.txt))
- 실차: `ros2 launch mitt_bringup real.launch.py vehicle:=3` + `aruco.launch.py`, domain 13, 바퀴 띄움, 주행 없음
- Teensy 응답: mode: 0 ([dbw_status.txt](dbw_status.txt))

## 판정: **PASS**

- 비교 대상 twin: `docs/build/evidence/vehicle3/gate5_launch_parity/20261221-005244_sim/` (커밋 9d044a7 (gate-bringup))
- 실차: 이 폴더 (커밋 9d044a7 (gate-bringup))

| 항목 | 판정 | 내용 | 근거 파일 |
|---|---|---|---|
| 컨트롤러 (이름, 타입, 상태) | PASS | 2줄 같음 | [controllers.txt](controllers.txt) |
| 하드웨어 인터페이스 (command/state, claimed) | PASS | 18줄 같음 | [hardware_interfaces.txt](hardware_interfaces.txt) |
| 하드웨어 컴포넌트 (이름, 상태, 인터페이스) | PASS | 8줄 같음 | [hardware_components.txt](hardware_components.txt) |
| 컨트롤러 파라미터 (ackermann_steering_controller) | PASS | 28개 중 다른 것: 없음; 원래 다른 것: /clock 구독 QoS (sim 시계일 때만 생김), robot_description (URDF는 아래 URDF 항목에서 비교), use_sim_time (twin은 sim 시계) | [controller_params.yaml](controller_params.yaml) |
| 컨트롤러 파일 (vehicle_config.controllers_for가 만든 것) | PASS | 주석 빼고 같음 | [controllers_file.yaml](controllers_file.yaml) |
| URDF (둘 다 실행 중인 robot_description) | PASS | `<hardware>` 안 1/4, `<gazebo>` 3/0, 그 밖 0/0 (twin만/실차만) | [urdf_compare.txt](urdf_compare.txt) |
| 플러그인 위쪽 노드가 양쪽에 다 있음 (/controller_manager, /ackermann_steering_controller, /joint_state_broadcaster, /robot_state_publisher, /twist_mux) | PASS | 모두 있음 | [nodes.txt](nodes.txt) |
| 한쪽에만 있는 노드가 모두 플러그인 아래쪽 | PASS | 모두 이유 있음 | [nodes.txt](nodes.txt) |

### 한쪽에만 있는 노드

| 노드 | 어느 쪽 | 이유 |
|---|---|---|
| `/aruco_detector` | 실차만 | 조향각 측정용 ArUco 검출 (marker_steering 입력) |
| `/camera/camera` | 실차만 | RealSense D455 드라이버 (ArUco 입력) |
| `/marker_steering` | 실차만 | vehicle 3 펌웨어가 각도 대신 effort를 받아서 Teensy의 각도 루프를 노트북으로 옮긴 것. 플러그인 아래 층이라 twin엔 필요 없음 |
| `/mitt_hardware` | 실차만 | ros2_control 하드웨어 플러그인(mitt_hardware/MittSystem)이 만드는 노드. 바뀌는 플러그인 그 자체 |
| `/mitt_teensy` | 실차만 | Teensy 펌웨어의 micro-ROS 노드 (twin에선 Gazebo가 차 역할) |
| `/rplidar` | 실차만 | LiDAR 드라이버 (twin은 ros_gz_bridge가 /scan을 냄) |
| `/scan_range_fix` | 실차만 | LiDAR 펌웨어의 range_max 오류·빔 수 변동 보정 릴레이 (twin 불필요) |
| `/gz_ros2_control` | twin만 | Gazebo 쪽 ros2_control 플러그인. 바뀌는 플러그인 그 자체 |
| `/ros_gz_bridge` | twin만 | Gazebo 센서·/clock을 ROS로 잇는 다리 (실차는 드라이버들이 대신) |

### 한쪽에만 있는 토픽 (참고)

```
실차만: /aruco/debug_image /aruco/detected /aruco/pose /aruco/yaw /camera/camera/color/camera_info /camera/camera/color/image_raw /camera/camera/color/image_raw/compressed /camera/camera/color/image_raw/compressedDepth /camera/camera/color/image_raw/theora /camera/camera/color/metadata /camera/camera/depth/camera_info /camera/camera/depth/image_rect_raw /camera/camera/depth/image_rect_raw/compressed /camera/camera/depth/image_rect_raw/compressedDepth /camera/camera/depth/image_rect_raw/theora /camera/camera/depth/metadata /camera/camera/extrinsics/depth_to_color /mitt/dbw/command /mitt/dbw/effort_command /mitt/dbw/status /mitt/dbw/teensy_status /scan_raw
twin만: /camera/camera_info /camera/image_raw /clock
```

## 보고서 행 (vehicle3.md 3절)

| Gate | Target | Measured | Trials | Procedure and conditions | Raw data |
|---|---|---|---|---|---|
| Same launch, sim and hardware | plugin only | PASS: Controllers, hardware interfaces and controller parameters identical (use_sim_time aside); URDF differs only in the ros2_control hardware plugin (gz_ros2_control/GazeboSimSystem vs mitt_hardware/MittSystem) and the twin's `<gazebo>` block; vehicle-only nodes, all below the plugin: aruco_detector, camera/camera, marker_steering, mitt_hardware, mitt_teensy, rplidar, scan_range_fix | 1 snapshot each side | real.launch.py vehicle:=3 (commit 9d044a7) and sim.launch.py vehicle:=3 headless (commit 9d044a7); node, topic and ros2_control listings, controller parameters and the running robot_description compared | `docs/build/evidence/vehicle3/gate5_launch_parity/20261221-005406_real/`, `docs/build/evidence/vehicle3/gate5_launch_parity/20261221-005244_sim/` |

## 실차의 컨트롤러

```
joint_state_broadcaster       joint_state_broadcaster/JointStateBroadcaster              active
ackermann_steering_controller ackermann_steering_controller/AckermannSteeringController  active
```
