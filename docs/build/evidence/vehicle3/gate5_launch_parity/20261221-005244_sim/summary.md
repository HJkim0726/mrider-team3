# Gate 5 — twin 쪽 기록 (20261221-005244)

- 실행: `ros2_ws/bringup/launch_gate5_sim.sh` (커밋 9d044a7, 환경은 [env.txt](env.txt))
- twin: `ros2 launch mitt_bringup sim.launch.py vehicle:=3 gz_args:="-r -s"`, domain 0, loopback

## 결과

| 항목 | 결과 | 근거 파일 |
|---|---|---|
| URDF: twin이 올린 것 vs 실차 xacro (`sim:=false`) | 같음 (`<hardware>` 플러그인과 `<gazebo>`만 다름) | [urdf_compare.txt](urdf_compare.txt) |
| 컨트롤러 파라미터 | twin은 sim.launch.py가 `vehicle_config.controllers_for`로 만든 파일을 씀 (복사본 controllers_file.yaml). real.launch.py도 같은 함수로 같은 파일을 만듦 | [controllers_file.yaml](controllers_file.yaml), [controller_params.yaml](controller_params.yaml) |
| F710 경로 주행 (deadman, 전진, 조향, 정지) | 통과 | [drive_check.json](drive_check.json) |

### twin의 컨트롤러

```
    joint_state_broadcaster       joint_state_broadcaster/JointStateBroadcaster              active
    ackermann_steering_controller ackermann_steering_controller/AckermannSteeringController  active
```

### twin의 하드웨어 컴포넌트

```
    Hardware Component 1
    	name: MittSystem
    	type: 
    	plugin name: 
    	state: id=3 label=active
    	command interfaces
    		front_left_steer_joint/position [available] [claimed]
    		front_right_steer_joint/position [available] [claimed]
    		rear_left_wheel_joint/velocity [available] [claimed]
    		rear_right_wheel_joint/velocity [available] [claimed]
```

### twin의 노드

```
    /ackermann_steering_controller
    /controller_manager
    /gz_ros2_control
    /joint_state_broadcaster
    /robot_state_publisher
    /ros_gz_bridge
    /twist_mux
```

## 남은 것: 실차 쪽

차를 연결하고 같은 항목을 찍어 이 폴더 옆에 `<date-time>_real/`로 둔 뒤 비교:

```bash
MITT_VEHICLE=3 source ros2_ws/setup_env.sh; export ROS_LOCALHOST_ONLY=0
ros2 launch mitt_bringup real.launch.py vehicle:=3
ros2 node list; ros2 control list_controllers
ros2 control list_hardware_components; ros2 control list_hardware_interfaces
```

기대: 컨트롤러 이름·타입·상태와 인터페이스는 같고, 하드웨어 컴포넌트의 플러그인만
`gz_ros2_control/GazeboSimSystem` -> `mitt_hardware/MittSystem`으로 바뀜.
실차에만 있는 노드(micro_ros_agent, marker_steering, rplidar, scan_range_fix)는 플러그인
아래쪽이라는 설명이 필요함. 특히 marker_steering은 "한쪽에만 노드를 추가하지 말라"
(`real.launch.py` docstring)와 부딪히는지 질문이 나올 수 있음: vehicle 3 펌웨어가 각도 대신
effort를 받아서 Teensy의 각도 루프를 노트북으로 옮긴 것이고, 하드웨어 플러그인 아래 층이라
twin에는 필요 없음.

## 보고서 행 (초안, 실차 쪽 기록 후 완성)

| Gate | Target | Measured | Trials | Procedure and conditions | Raw data |
|---|---|---|---|---|---|
| Same launch, sim and hardware | plugin only | Twin: URDF differs only in the ros2_control hardware plugin and `<gazebo>`; vehicle side pending | 1 snapshot (twin) | sim.launch.py vehicle:=3 headless vs xacro sim:=false, same commit | `docs/build/evidence/vehicle3/gate5_launch_parity/20261221-005244_sim/` |
