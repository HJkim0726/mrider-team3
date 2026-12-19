# ros2_ws

MITT 차량의 ROS 2 Humble 워크스페이스입니다. 이 문서는 노트북에서 **라이다와 카메라를
단독으로 구동**하는 방법을 다룹니다. 차량 전체 bring-up(`real.launch.py`)은
[docs/build/05-software.md](../docs/build/05-software.md) §5.10을 보세요.

아래 명령은 모두 2026-12-02에 노트북 한 대에서 실제 센서로 확인했습니다
(RPLIDAR A1M8, 펌웨어 1.20 / USB 웹캠 `32e6:9221`). RealSense D455(§3)는 2026-12-19에 확인했습니다.

## 0. 준비 (한 번만)

```bash
sudo apt install -y ros-humble-rplidar-ros ros-humble-usb-cam ros-humble-rviz2
sudo usermod -aG dialout $USER      # 라이다 시리얼 포트 권한. 다시 로그인해야 적용됨
```

**모든 터미널에서** 환경을 먼저 잡습니다. `N`은 차량 번호(1, 2, 3)이고 ROS 도메인이
`10 + N`으로 정해집니다. 센서를 띄운 터미널과 확인하는 터미널의 번호가 다르면 토픽이
보이지 않습니다.

```bash
cd ~/git/mrider-team3
MITT_VEHICLE=N source ros2_ws/setup_env.sh
```

## 한 번에 띄우기: `bringup/launch_sensors_all.sh`

라이다, 카메라, RViz를 한 번에 띄웁니다. 아래 §1, §2의 명령과 같은 설정이며, RViz 창을
닫거나 Ctrl-C를 누르면 띄운 노드가 모두 종료됩니다.

```bash
ros2_ws/bringup/launch_sensors_all.sh                  # 도메인 0
MITT_VEHICLE=N ros2_ws/bringup/launch_sensors_all.sh   # 차량 N, 도메인 10 + N
```

- 장치 기본값: 라이다 `/dev/mitt_lidar`(없으면 `/dev/ttyUSB0`), 카메라 `/dev/mitt_camera`.
  다르면 `LIDAR_PORT=/dev/ttyUSB1`, `CAMERA_DEVICE=/dev/video2`처럼 넘깁니다.
- `NO_RVIZ=1`: RViz 없이 센서만 띄웁니다.
- 장치·패키지가 없으면 노드를 띄우기 전에 이유를 출력하고 멈춥니다. 노드가 시작 중에
  죽거나 15초 안에 `/scan`, `/camera/image_raw`가 안 나오면 로그 끝부분을 보여주고 멈춥니다.
- 노드 로그는 `/tmp/mitt_sensors.XXXXXX/`에 남습니다(경로는 시작할 때 출력).
- RViz 설정은 [`resources/sensors_all.rviz`](resources/sensors_all.rviz)입니다. 고정 프레임
  `laser_link` 위에 `/scan`, 옆 패널에 `/camera/image_raw`. RViz에서 바꾼 뒤 저장하려면
  **File → Save Config**로 이 파일에 덮어쓰면 됩니다.

## 1. 라이다 (RPLIDAR A1M8)

### 연결 확인

라이다는 USB 어댑터 보드(CP2102, `10c4:ea60`)를 통해 USB 시리얼로 연결됩니다. 전원도
같은 USB 케이블로 받습니다.

```bash
lsusb | grep 10c4:ea60       # "Silicon Labs CP210x UART Bridge"가 보여야 함
ls -l /dev/ttyUSB*           # 보통 /dev/ttyUSB0
```

udev 규칙으로 `/dev/mitt_lidar`를 만들어 두었다면 아래 `/dev/ttyUSB0` 자리에 그 이름을
쓰면 됩니다(05-software §5.6, `idVendor=="10c4"`, `idProduct=="ea60"`).

### 구동

터미널 두 개가 필요합니다. 드라이버는 `/scan_raw`를 내고, `scan_range_fix`가 그것을
고쳐서 `/scan`으로 냅니다.

```bash
# 터미널 1 - 드라이버
ros2 run rplidar_ros rplidar_node --ros-args \
  -p serial_port:=/dev/ttyUSB0 -p serial_baudrate:=115200 \
  -p frame_id:=laser_link -p angle_compensate:=false \
  -r scan:=/scan_raw

# 터미널 2 - range_max 보정
python3 ros2_ws/src/mitt_bringup/scripts/scan_range_fix.py
# colcon으로 빌드했다면: ros2 run mitt_bringup scan_range_fix.py
```

정상이면 터미널 1에 `RPLidar health status : OK.`가, 터미널 2에 `driver reports ...
range_max=0.0; publishing 0.15..12.0 instead.` 경고가 한 번 찍힙니다. 이 경고는 예상된
것입니다(아래 "왜 이렇게 하나" 참고).

### 확인

```bash
ros2 topic hz /scan          # 약 10~11 Hz
ros2 topic echo --once /scan --field range_max    # 12.0 이어야 함. 0.0 이면 보정 노드가 안 떠 있음
```

RViz로 보기:

```bash
rviz2
```

1. 왼쪽 **Global Options → Fixed Frame**을 `laser_link`로 입력
2. **Add → By topic → /scan → LaserScan**
3. LaserScan의 **Topic → Reliability Policy**를 `Best Effort`로, **Size (m)**를 `0.04` 정도로

### 왜 이렇게 하나 (펌웨어 1.20 문제)

`rplidar_ros` 2.1.4는 시작할 때 라이다에 지원 스캔 모드를 묻는데, 펌웨어 1.20은 빈 목록을
돌려줍니다. 그 결과:

- `angle_compensate:=true`로 띄우면 노드가 `std::bad_array_new_length`로 **죽습니다**.
  그래서 `false`로 띄웁니다.
- `range_max`가 **0.0**으로 나옵니다. 거리로 점을 거르는 쪽(costmap 등)에서는 모든 점이
  버려집니다. `scan_range_fix`가 이 값을 0.15~12.0 m(시뮬레이션과 같은 값)로 고칩니다.
- `scan_mode:=Standard` 같은 모드 지정도 "not supported"로 실패합니다.

근본 해결은 라이다 펌웨어 업데이트(SLAMTEC 공식 도구, Windows)입니다. 업데이트 후
드라이버가 정상 `range_max`를 주면 `scan_range_fix`는 값을 건드리지 않고 그대로
전달만 합니다. `real.launch.py`도 같은 구성(드라이버 → `/scan_raw` → `scan_range_fix`
→ `/scan`)으로 되어 있습니다.

## 2. 카메라 (USB 웹캠)

### 장치 찾기 - `/dev/video0`이 아닐 수 있음

노트북 내장 웹캠이 있으면 그게 `/dev/video0`을 차지합니다. 외장 카메라를 꼭 이름으로
확인하세요.

```bash
v4l2-ctl --list-devices
```

```
Web  Camera: Web  Camera (usb-0000:00:14.0-6):
	/dev/video2          <- 이것 (외장 카메라의 첫 번째 노드)
	/dev/video3
LG HD WebCam: LG HD WebCam (usb-0000:00:14.0-7):
	/dev/video0          <- 노트북 내장 카메라
	/dev/video1
```

번호는 꽂는 순서에 따라 바뀌므로, udev 규칙으로 고정 이름 `/dev/mitt_camera`를 만들어
씁니다. `real.launch.py`의 기본값도 `camera_device:=/dev/mitt_camera`입니다.

### udev 규칙 (한 번만)

[05-software §5.6](../docs/build/05-software.md)의 카메라 줄을 `/etc/udev/rules.d/99-mrider.rules`에
넣습니다. 고정 이름과 함께, 카메라가 꽂힐 때마다 아래 두 설정을 자동으로 적용합니다.

```
SUBSYSTEM=="video4linux", ATTRS{idVendor}=="32e6", ATTRS{idProduct}=="9221", ATTR{index}=="0", SYMLINK+="mitt_camera", RUN+="/usr/bin/v4l2-ctl -d $devnode -c exposure_dynamic_framerate=0 -c power_line_frequency=2"
```

```bash
sudo udevadm control --reload-rules     # 그다음 카메라를 뽑았다가 다시 꽂기
ls -l /dev/mitt_camera                  # -> video2 (외장 카메라의 첫 번째 노드)
v4l2-ctl -d /dev/mitt_camera -C exposure_dynamic_framerate,power_line_frequency   # 0, 2
```

- `exposure_dynamic_framerate=0`: 켜져 있으면 실내에서 카메라가 노출을 늘리려고 스스로
  프레임을 버려 **20 fps**가 됩니다. 끄면 **30 fps**(2026-12-02 실측). ROS 문제가 아닙니다.
- `power_line_frequency=2`: 한국 전원 60 Hz. 출고값 50 Hz는 형광등 아래에서 줄무늬가 생깁니다.

이 두 설정은 카메라를 다시 꽂으면 초기화되고 `usb_cam`도 건드리지 않으므로, udev 규칙
없이 쓸 때는 매번 직접 넣어야 합니다.

```bash
v4l2-ctl -d /dev/video2 -c exposure_dynamic_framerate=0 -c power_line_frequency=2
```

### 구동

```bash
ros2 run usb_cam usb_cam_node_exe --ros-args \
  -r __node:=camera_front -r __ns:=/camera \
  -p video_device:=/dev/mitt_camera \
  -p pixel_format:=mjpeg2rgb -p image_width:=1280 -p image_height:=720 -p framerate:=30.0 \
  -p camera_name:=camera_front -p frame_id:=camera_optical_link
```

udev 규칙이 아직 없으면 `video_device`에 `/dev/video2`처럼 실제 번호를 넣습니다.

`pixel_format`은 반드시 `mjpeg2rgb`로 둡니다. 이 카메라는 1280×720에서 YUYV로는
10 fps, MJPG로는 30 fps가 나옵니다(`v4l2-ctl -d /dev/mitt_camera --list-formats-ext`).

토픽 이름은 `-r image_raw:=...` 리매핑이 아니라 **네임스페이스(`__ns:=/camera`)**로
맞춥니다. 리매핑은 원본 이미지 토픽만 옮기고 압축 토픽은 `/image_raw/compressed`에
남겨 둡니다. 네임스페이스를 쓰면 아래가 모두 `/camera` 아래로 정렬되며,
`real.launch.py`도 같은 방식입니다.

```
/camera/image_raw
/camera/image_raw/compressed
/camera/camera_info
```

시작할 때 `Camera calibration file ... not found` 에러가 나오는 것은 정상입니다. 아직
캘리브레이션 파일이 없다는 뜻이고, 이미지는 그대로 나옵니다. 캘리브레이션은
[06-bench-test §6.7](../docs/build/06-bench-test.md)에서 하고, 결과 파일은
`-p camera_info_url:=file:///절대/경로/camera_front.yaml`로 넘깁니다.

### 확인

```bash
ros2 topic hz /camera/image_raw     # 약 30 Hz
ros2 run rqt_image_view rqt_image_view /camera/image_raw
```

## 3. 뎁스 카메라 (RealSense D455)

2026-12-19에 노트북(Ubuntu 22.04, 커널 6.8, ROS 2 Humble)에서 D455
(펌웨어 5.17.0.10, librealsense / realsense-ros 2.59.2 / 4.59.2)로 확인했습니다.
**컬러·깊이 영상은 정상, IMU는 이 PC에서 동작하지 않습니다**(아래 "IMU" 참고).

### 설치 (한 번만)

ROS 저장소의 패키지를 씁니다. Intel 저장소의 커널 모듈 패키지 `librealsense2-dkms`는
커널 6.8과 맞지 않으므로 **설치하지 않습니다**.

```bash
sudo apt update
sudo apt install ros-humble-librealsense2* ros-humble-realsense2-camera ros-humble-realsense2-description
```

USB 접근 권한을 주는 udev 규칙을 설치하고, **규칙 적용 후 카메라를 뽑았다 다시 꽂습니다**.

```bash
sudo curl -o /etc/udev/rules.d/99-realsense-libusb.rules \
  https://raw.githubusercontent.com/IntelRealSense/librealsense/master/config/99-realsense-libusb.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### 연결 확인

D455는 반드시 **USB 3 포트**에 꽂습니다. USB 2로 잡히면 해상도·fps가 제한됩니다.

```bash
lsusb | grep 8086:0b5c          # "Intel(R) RealSense(TM) Depth Camera 455"
source /opt/ros/humble/setup.bash
rs-enumerate-devices -s         # RealSense D455, 시리얼, 펌웨어가 한 줄로 나오면 OK
```

`rs-enumerate-devices`는 ROS 패키지에 들어 있어서 `/opt/ros/humble/setup.bash`를 source해야
찾을 수 있습니다. 시리얼 번호가 `lsusb`/커널 로그와 다른 것은 정상입니다(그쪽은 칩 번호).

### 구동

```bash
ros2 launch realsense2_camera rs_launch.py
```

| 토픽 | 내용 |
|---|---|
| `/camera/camera/color/image_raw` | 컬러 영상, 약 30 Hz (1280x720) |
| `/camera/camera/color/camera_info` | 컬러 카메라 내부 파라미터 |
| `/camera/camera/depth/image_rect_raw` | 깊이 영상, 약 30 Hz (848x480) |
| `/camera/camera/aligned_depth_to_color/image_raw` | 컬러에 맞춘 깊이, `align_depth.enable:=true`일 때만 |

> 차량 스택은 카메라 토픽으로 `/camera/image_raw`를 씁니다([software.md](../docs/design/software.md)).
> D455를 차량 카메라로 쓰려면 `/camera/camera/color/image_raw`를 리매핑해야 합니다. 아직 하지 않았습니다.

### 확인

```bash
ros2 topic hz /camera/camera/color/image_raw        # 약 26~30 Hz (hz 도구 부하로 조금 낮게 나옴)
ros2 topic hz /camera/camera/depth/image_rect_raw
```

시작할 때 나오는 `No valid configuration file found at ~/.realsense-config.json` 경고는
기본 설정을 쓴다는 뜻이라 무시해도 됩니다.

### ArUco 마커 인식: `bringup/launch_aruco.sh`

D455, ArUco 인식 노드(`src/mitt_perception`), RViz(원본 영상 + 인식 영상)를 한 번에 띄웁니다.
colcon 빌드 없이 동작합니다.

```bash
ros2_ws/bringup/launch_aruco.sh                  # 도메인 0
MITT_VEHICLE=N ros2_ws/bringup/launch_aruco.sh   # 차량 N
NO_RVIZ=1 ros2_ws/bringup/launch_aruco.sh        # RViz 없이
```

- 대상 마커: `DICT_4X4_50`, id 1. 설정은 [`src/mitt_perception/config/aruco.yaml`](src/mitt_perception/config/aruco.yaml).
- 출력: `/aruco/detected`(Bool), `/aruco/pose`(카메라 광학 좌표계: x 오른쪽, y 아래, z 앞),
  TF `camera_color_optical_frame → aruco_marker_1`, `/aruco/debug_image`(오른쪽 위에 x y z / roll pitch yaw).
- **`marker_length`는 흰 여백을 뺀 검은 사각형 한 변(m)입니다.** 거리가 이 값에 비례해서 틀어집니다.
  깊이 영상과 비교해 맞는지 확인하세요.
- 노드 로그는 `/tmp/mitt_aruco.XXXXXX/`에 남습니다.

### IMU (동작 안 함, 보류)

`enable_gyro:=true enable_accel:=true unite_imu_method:=2`로 띄우면 `/camera/camera/imu`
토픽은 생기지만 메시지가 오지 않습니다. 드라이버 로그에 `Motion Module failure ... Hardware Error`,
커널 로그에 `hid-sensor-hub ... No report with id 0xffffffff found`가 남고, ROS 없이
`rs-data-collect`로 읽어도 데이터가 0개입니다.

- 이 librealsense는 IMU를 커널 센서 드라이버(`hid_sensor_accel_3d`, `hid_sensor_gyro_3d`)를 통해
  읽습니다. 커널 6.8에는 Intel의 D4xx IMU 패치가 없어서 이 경로가 실패하는 것으로 보입니다(추정, 미검증).
- 커널 HID 드라이버를 떼어 내면(`/sys/bus/usb/drivers/usbhid/unbind`) IMU 모듈 자체가 사라집니다.
  해결책이 아닙니다. 떼어 냈다면 **카메라를 다시 꽂아** 원상복구하세요.
- 필요해지면: librealsense를 소스에서 `-DFORCE_RSUSB_BACKEND=ON`으로 빌드(+ realsense-ros 재빌드).
  그 전에 다른 PC(RealSense Viewer)에서 IMU가 나오는지 보면 하드웨어 고장과 구분할 수 있습니다.

## 4. 문제가 생기면

| 증상 | 원인 / 해결 |
|---|---|
| `/dev/ttyUSB0` 열기 실패 (permission denied) | `dialout` 그룹이 아님. §0의 `usermod` 후 다시 로그인. 급하면 `sudo chmod 666 /dev/ttyUSB0` (재부팅·재연결 시 초기화) |
| 라이다 노드가 `std::bad_array_new_length`로 종료 | `angle_compensate:=false`를 빼먹음 |
| `/scan`은 오는데 RViz·costmap에 점이 없음 | `range_max`가 0.0. `scan_range_fix`가 떠 있는지, `/scan_raw`가 아니라 `/scan`을 보고 있는지 확인 |
| 다른 터미널에서 토픽이 안 보임 | 그 터미널에서 `MITT_VEHICLE=N source ros2_ws/setup_env.sh`를 같은 `N`으로 했는지 확인 |
| 카메라 화면이 노트북 내장 카메라 | `video_device`가 `/dev/video0`. `/dev/mitt_camera`를 쓰거나 `v4l2-ctl --list-devices`로 외장 카메라 번호 확인 |
| `/dev/mitt_camera`가 없음 | udev 규칙 미설치, 또는 설치 후 카메라를 다시 꽂지 않음. 다른 모델이면 `udevadm info -q property -n /dev/videoN \| grep -E 'ID_VENDOR_ID\|ID_MODEL_ID'`로 VID/PID 확인 후 규칙 수정 |
| 카메라가 10 fps | `pixel_format`이 YUYV. `mjpeg2rgb`로 |
| 카메라가 20 fps | `exposure_dynamic_framerate`가 1. udev 규칙 확인, 또는 `v4l2-ctl -d /dev/mitt_camera -c exposure_dynamic_framerate=0` |
| 압축 토픽이 `/image_raw/compressed`에 있음 | `-r image_raw:=` 리매핑을 썼음. `-r __ns:=/camera`로 |
| 노드를 Ctrl-C로 끌 때 `rclcpp::exceptions::RCLError` | `rplidar_node`가 종료 중에 내는 메시지. 동작과 무관 |
| `rs-enumerate-devices`: "No device detected" | `lsusb \| grep 0b5c`로 확인. 없으면 다시 꽂기(USB-C 쪽 접촉이 헐거우면 끊김이 잦음). udev 규칙 설치 직후라면 다시 꽂아야 적용됨 |
| `rs-enumerate-devices`: command not found | `source /opt/ros/humble/setup.bash` 안 함 |
| realsense 노드: "No RealSense devices were found!" 반복 | 위와 같음. 다른 RealSense 프로세스가 장치를 잡고 있지 않은지 `pgrep -fa realsense` |
| realsense 노드가 Ctrl-C에 5초 넘게 안 꺼짐 | 장치를 닫는 데 시간이 걸림. 기다리면 SIGTERM으로 종료됨 |
| ArUco 토픽이 다른 터미널에서 안 보임 | 예전 설정으로 떠 있던 ros2 데몬. `ros2 daemon stop` 후 다시 확인 |
