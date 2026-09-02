# PX4-Modifying-Lattepanda

LattePanda에서 ROS 2 Humble을 사용해 PX4 비행제어기와 통신하고, 사용자 정의 비행 궤적과 제어 모드를 전달하며, Dynamixel 서보를 구동하고 실험 데이터를 기록하기 위한 `colcon` 워크스페이스입니다.

이 저장소는 단순한 PX4 Offboard 예제뿐 아니라 다음 요소를 한곳에 포함합니다.

- PX4 uORB와 대응하는 ROS 2 메시지 정의
- LattePanda와 PX4 사이의 uXRCE-DDS 통신 노드
- 사용자 정의 위치·속도 궤적 생성기
- 키보드 기반 제어 모드 전환기
- Dynamixel 서보 제어 및 재부팅 도구
- 비행 데이터 rosbag 기록
- PX4 Offboard 및 Dynamixel SDK 예제

> **안전 경고**
>
> 이 코드는 실제 비행체의 모터와 서보에 명령을 보낼 수 있습니다. 처음 실행할 때는 반드시 프로펠러를 제거하고, 기체를 고정하고, 비상 정지 수단을 준비한 상태에서 토픽과 명령 방향을 확인하십시오. `px4_ros_com`의 사용자 제어기와 `px4_offboard` 예제를 동시에 실행하면 서로 다른 setpoint가 충돌할 수 있습니다.

## 시스템 구성

기본적으로 다음 구성을 전제로 합니다.

- Ubuntu 22.04 계열
- ROS 2 Humble
- LattePanda companion computer
- PX4 기반 비행제어기(개발 당시 Pixhawk 6X)
- PX4 uXRCE-DDS client와 Micro XRCE-DDS Agent
- Dynamixel Protocol 2.0 서보(ID 1~4, 선택적으로 ID 5)
- 기본 Dynamixel 포트 `/dev/ttyU2D2`, baudrate `1,000,000`

데이터 흐름은 다음과 같습니다.

```text
keyboard_teleop_v3 ── control_mode_flags ─┬─> px4_ros_com/listen_and_speak_ros
                                          └─> custom_trajectory_generation
                                                       │
                                /fmu/in/custom_command_*│
                                                       v
LattePanda ROS 2 <── uXRCE-DDS Agent ──> PX4 flight controller
       │                                      │
       ├─ servo_angle_cmd ─> Dynamixel IDs 1~4
       └─ data_logging_msg ─> rosbag
```

## 디렉터리 구성

| 경로 | 역할 |
| --- | --- |
| `px4_msgs/` | PX4 uORB에 대응하는 ROS 2 메시지와 서비스 정의 |
| `px4_ros_com/` | PX4 통신, 사용자 제어, 궤적 생성, Offboard C++ 예제 |
| `keyboard_teleop_v3/` | 키보드 입력을 `control_mode_flags`로 발행 |
| `quadrotor_controller/` | Dynamixel 서보 명령, 상태 읽기, torque-off/reboot |
| `cf_bag/` | `/data_logging_msg`를 별도 rosbag으로 기록하는 노드 |
| `px4-offboard/` | Python Offboard 원형 궤적 및 RViz 시각화 예제 |
| `DynamixelSDK/` | ROBOTIS Dynamixel 저수준 통신 라이브러리와 예제 |
| `dynamixel-workbench/` | Dynamixel 검색, 설정 및 read/write 도구 |
| `dynamixel-workbench-msgs/` | Dynamixel Workbench용 메시지와 서비스 |
| `data_logging/` | ROS 1 형식의 과거 로깅 소스. 빌드 파일이 없어 현재 워크스페이스 빌드 대상이 아님 |
| `data_log_bag/` | 기존 rosbag 데이터(`.db3`)와 메타데이터 |
| `third_party/` | 외부 라이브러리 사본. 상위의 실제 패키지와 중복 수정하지 않도록 주의 |
| `build/`, `install/`, `log/` | `colcon`이 생성하는 산출물. 소스가 아님 |

현재 `colcon list`에서 인식되는 패키지는 12개입니다.

```text
cf_bag
dynamixel_sdk
dynamixel_sdk_custom_interfaces
dynamixel_sdk_examples
dynamixel_workbench
dynamixel_workbench_msgs
dynamixel_workbench_toolbox
keyboard_teleop_v3
px4_msgs
px4_offboard
px4_ros_com
quadrotor_controller
```

## 설치와 빌드

### 1. ROS 환경 준비

ROS 2 Humble과 `colcon`, Eigen, rosbag2, RViz 및 이 저장소의 `package.xml`에 선언된 의존성이 필요합니다. ROS가 설치되어 있다면 먼저 의존성을 확인합니다.

```bash
source /opt/ros/humble/setup.bash
cd /home/parkjeongsu/PX4-Modifying-Lattepanda
rosdep install --from-paths . --ignore-src -r -y
```

Micro XRCE-DDS Agent는 사용 중인 PX4 버전에 맞게 별도로 설치해야 합니다. 최신 PX4 uXRCE-DDS 구성에서는 보통 `MicroXRCEAgent` 실행 파일을 사용합니다.

### 2. 전체 빌드

```bash
source /opt/ros/humble/setup.bash
cd /home/parkjeongsu/PX4-Modifying-Lattepanda
colcon build --symlink-install --event-handlers console_cohesion+
source install/setup.bash
```

새 터미널을 열 때마다 ROS와 워크스페이스 환경을 다시 불러와야 합니다.

```bash
source /opt/ros/humble/setup.bash
source /home/parkjeongsu/PX4-Modifying-Lattepanda/install/setup.bash
```

PX4 메시지만 변경했을 때는 다음처럼 선택 빌드할 수 있습니다.

```bash
colcon build --packages-select px4_msgs --cmake-clean-cache
source install/setup.bash
```

메시지와 PX4 통신 코드를 함께 다시 빌드하려면:

```bash
colcon build --packages-select px4_msgs px4_ros_com
source install/setup.bash
```

`px4_msgs`는 연결할 PX4 펌웨어의 uORB 정의와 일치해야 합니다. 현재 메시지 동기화 기준과 보존된 사용자 정의 메시지는 [PX4_MESSAGE_SYNC.md](PX4_MESSAGE_SYNC.md)를 참고하십시오.

## 실행 전 점검

### PX4 통신

Pixhawk에서 uXRCE-DDS client가 실행되고 있어야 합니다. UDP 8888을 사용하는 경우 LattePanda에서 Agent를 실행합니다.

```bash
MicroXRCEAgent udp4 -p 8888
```

환경에 구형 `micro-ros-agent`만 설치되어 있다면 다음 형식일 수 있습니다.

```bash
micro-ros-agent udp4 --port 8888 -v
```

다른 터미널에서 ROS 2 토픽을 확인합니다.

```bash
ros2 topic list | sort
ros2 topic echo /fmu/out/vehicle_status --once
```

`/fmu/out/*` 토픽이 보이지 않으면 비행 노드를 실행하기 전에 PX4 client, Agent 포트, 방화벽 및 메시지 버전부터 확인하십시오.

### Dynamixel 연결

기본 코드는 `/dev/ttyU2D2`를 사용합니다.

```bash
ls -l /dev/ttyU2D2
```

장치 접근 권한이 없다면 현재 사용자를 `dialout` 그룹에 추가한 뒤 다시 로그인해야 할 수 있습니다.

```bash
sudo usermod -aG dialout "$USER"
```

포트명이 다르면 `quadrotor_controller/src/dynamixel_fix.cpp`의 `DEVICENAME`을 수정하고 다시 빌드해야 합니다. `dynamixel_reboot`는 포트명을 ROS 파라미터로 받을 수 있습니다.

## 기본 운용 순서

각 명령은 별도 터미널에서 실행하고, 매번 ROS와 워크스페이스를 source합니다.

### 1. DDS Agent 실행

```bash
MicroXRCEAgent udp4 -p 8888
```

### 2. Dynamixel 서보 제어 노드 실행

프로펠러를 제거하고 서보의 ID, 중심 위치 및 회전 방향을 먼저 확인합니다.

```bash
ros2 run quadrotor_controller dynamixel_fix
```

이 노드는:

- ID 1~4를 position mode로 설정하고 torque를 켭니다.
- `servo_angle_cmd`의 라디안 명령을 Dynamixel position tick으로 변환합니다.
- 실제 위치를 읽어 `servo_angle`로 발행합니다.
- 정상 종료 시 ID 1~4의 torque를 끕니다.

현재 콜백은 `servo_angle_cmd.data[0]`부터 `[4]`까지 접근하므로 명령 배열에 최소 5개 값이 필요합니다. 반면 ID 5의 실제 read/write 코드는 대부분 주석 처리되어 있어 다섯 번째 `servo_angle` 값은 유효하지 않을 수 있습니다.

### 3. PX4 사용자 비행 노드 실행

```bash
ros2 launch px4_ros_com v3_flight_launcher.launch.py
```

이 launch 파일은 다음을 실행합니다.

- `listen_and_speak_ros`
- `custom_trajectory_generation`
- 3초 뒤 `ros2 bag record /data_logging_msg`

`listen_and_speak_ros`는 PX4의 위치, 속도, 자세, 토크, 추력, 모터 출력, 질량중심 및 적응제어 상태를 구독하고 다음 데이터를 발행합니다.

- `/fmu/in/custom_control_mode`
- `/fmu/in/servo_angle`
- `servo_angle_cmd`
- `torque_cmd`, `force_cmd`, `thrust_cmd`
- `data_logging_msg`

서보 명령에는 기본 8 Hz의 2차 Butterworth 저역통과필터가 적용되며 파라미터로 바꿀 수 있습니다.

```bash
ros2 run px4_ros_com listen_and_speak_ros --ros-args \
  -p servo_lpf_fc_hz:=8.0 \
  -p servo_lpf_fs_hz:=100.0
```

### 4. 키보드 제어기 실행

```bash
ros2 run keyboard_teleop_v3 keyboard_teleop_node
```

발행되는 배열은 다음 의미를 가집니다.

```text
[DoB, COM/position, trajectory, payload, L1, reserved]
```

| 키 | 동작 |
| --- | --- |
| `d` | disturbance observer 토글 |
| `p` | COM/position 모드 토글 |
| `g` | 사용자 궤적 토글 |
| `t` | payload 궤적 토글 |
| `l` | L1 adaptive controller 토글 |
| `q` | 키보드 노드 종료 |

실제 코드 기준으로 `p`를 켜면 15초 타이머 두 개가 시작되고, `p`가 계속 켜져 있으면 `g`가 자동으로 켜집니다. payload 자동 활성화 대입문은 주석 처리되어 있어 `t`는 자동으로 켜지지 않습니다. 콘솔 문구와 주석에는 10초, 40초 또는 45초라는 오래된 표기가 섞여 있지만 실제 동작 기준은 15초입니다.

### 5. 상태 확인

```bash
ros2 node list
ros2 topic hz /fmu/out/vehicle_odometry
ros2 topic echo /control_mode_flags
ros2 topic echo /servo_angle
```

### 6. 종료

먼저 키보드에서 제어 플래그를 끄고, PX4를 안전 상태로 만든 뒤 각 노드를 `Ctrl+C`로 종료합니다. rosbag 프로세스가 남아 있는지 확인합니다.

```bash
pgrep -af 'ros2 bag record'
```

필요한 recorder PID가 남아 있다면 해당 프로세스에 `SIGINT`를 보내 정상적으로 bag 인덱스를 마무리합니다.

```bash
kill -INT <PID>
```

## 사용자 정의 궤적

`custom_trajectory_generation`은 `control_mode_flags[2]`가 1일 때 200 Hz로 위치와 속도 명령을 발행합니다.

- 위치: `/fmu/in/custom_command_position_mode`
- 속도 feed-forward: `/fmu/in/custom_command_velocity_mode`
- 시작 ramp-in: 3초
- 종료 ramp-down: 3초
- 기본 궤적: Lissajous

궤적 종류는 현재 ROS 파라미터가 아니라 `custom_trajectory_generation.cpp`에 하드코딩되어 있습니다.

```cpp
traj_type_ = TrajType::Lissajous;
// traj_type_ = TrajType::Circle;
```

Circle로 바꾸거나 진폭·주파수를 수정했다면 `px4_ros_com`을 다시 빌드하십시오.

## Dynamixel 관리

### Torque-off 및 reboot

기본값은 `/dev/ttyU2D2`, 1 Mbps, Protocol 2.0, ID 1~5, reboot 활성화입니다.

```bash
ros2 run quadrotor_controller dynamixel_reboot
```

파라미터 지정 예:

```bash
ros2 run quadrotor_controller dynamixel_reboot --ros-args \
  -p device_name:=/dev/ttyUSB0 \
  -p baudrate:=1000000 \
  -p protocol:=2.0 \
  -p ids:="[1, 2, 3, 4]" \
  -p reboot:=true \
  -p attempts:=2 \
  -p inter_delay_ms:=50
```

### Workbench 예제

연결된 모터 탐색이나 ping에는 빌드된 `dynamixel_workbench_toolbox` 예제를 사용할 수 있습니다. 각 예제는 소스에 장치명, baudrate 또는 ID가 고정되어 있을 수 있으므로 실행 전 해당 예제 코드를 확인하십시오.

```bash
ros2 run dynamixel_workbench_toolbox find_dynamixel
ros2 run dynamixel_workbench_toolbox ping
ros2 run dynamixel_workbench_toolbox monitor
```

## Offboard 예제

`px4_offboard`는 Python 기반 원형 위치 궤적 예제입니다. 사용자 정의 비행 제어 스택을 검증하는 기본 운용과는 별도로 사용하십시오.

SITL/RViz 예제:

```bash
ros2 launch px4_offboard offboard_position_control.launch.py
```

하드웨어용 기본 파라미터(`radius=2.0`, `altitude=3.0`, `omega=0.5`):

```bash
ros2 launch px4_offboard offboard_hardware_position_control.launch.py
```

시각화만 실행:

```bash
ros2 launch px4_offboard visualize.launch.py
```

이 노드는 Offboard 모드와 arm 상태가 확인된 뒤 `/fmu/in/trajectory_setpoint`를 발행합니다. 좌표는 PX4의 NED 기준이며 고도는 음의 Z로 설정됩니다. 실제 비행 전 원점, 좌표계, 반경, 각속도와 고도를 반드시 확인하십시오.

## 데이터 기록과 재생

`v3_flight_launcher.launch.py`는 현재 디렉터리에 `/data_logging_msg` rosbag을 자동 생성합니다.

별도의 `cf_bag` 노드를 사용하면 `~/rosbags/v3_data_YYYYMMDD_HHMMSS`에 기록하려고 시도합니다.

```bash
ros2 run cf_bag cf_bag
```

기록 확인과 재생:

```bash
ros2 bag info <bag-directory>
ros2 bag play <bag-directory>
```

`cf_bag` 구현은 실행한 recorder PID를 `recording_pid_`에 저장하지 않기 때문에 노드를 종료해도 recorder가 남을 수 있습니다. 실험 후 반드시 `pgrep -af 'ros2 bag record'`로 확인하십시오.

`data_log_bag/`은 기존 기록 데이터이며 실행 패키지가 아닙니다.

## 개별 예제

PX4 메시지 수신 확인:

```bash
ros2 launch px4_ros_com sensor_combined_listener.launch.py
ros2 run px4_ros_com vehicle_gps_position_listener
```

테스트 메시지 발행:

```bash
ros2 run px4_ros_com debug_vect_advertiser
```

C++ Offboard 예제:

```bash
ros2 launch px4_ros_com offboard_control_launch.yaml
```

## 알려진 주의사항

- 저장소의 PX4 메시지 정의와 실제 펌웨어 메시지가 다르면 DDS 토픽이 연결되지 않거나 데이터 해석이 깨질 수 있습니다.
- `v3_flight_launcher`는 rosbag 출력 경로를 명시하지 않으므로 실행 위치에 `rosbag2_...` 디렉터리를 생성합니다.
- `cf_bag`은 recorder 프로세스를 확실히 종료하지 못할 수 있습니다.
- `dynamixel_fix`는 5개짜리 서보 명령 배열을 가정하지만 ID 5 제어는 불완전합니다.
- Dynamixel 장치명 `/dev/ttyU2D2`는 비표준 별칭이므로 udev 설정 또는 실제 장치 경로를 확인해야 합니다.
- 키보드 노드의 안내 문구와 실제 자동 전환 시간에 불일치가 있습니다. 실제 타이머는 15초입니다.
- `data_logging/`은 ROS 1 헤더를 사용하는 과거 코드이며 현재 `colcon` 패키지가 아닙니다.
- `px4_ros_com` Offboard 예제, Python `px4_offboard`, 사용자 정의 궤적 노드를 동시에 사용하지 마십시오.
- `build/`, `install/`, `log/`, `__pycache__/`는 생성 파일이므로 소스 변경 대상으로 취급하지 마십시오.

## 문제 해결

빌드 패키지 확인:

```bash
colcon list
```

빌드 오류 후 특정 패키지만 깨끗하게 재구성:

```bash
colcon build --packages-select <package-name> --cmake-clean-cache
```

토픽 타입 및 연결 수 확인:

```bash
ros2 topic info /fmu/out/vehicle_status -v
ros2 topic type /fmu/out/vehicle_status
```

DDS 통신은 되지만 데이터가 보이지 않으면 QoS도 확인하십시오. PX4 센서 출력 노드 다수는 sensor-data QoS(Best Effort)를 사용합니다.

Dynamixel 통신 실패 시 다음 순서로 확인합니다.

1. 전원과 공통 접지
2. USB 장치명과 권한
3. baudrate와 Protocol 버전
4. 서보 ID 중복 여부
5. 각 모델의 control table 주소 호환성

## 추가 문서

- [Code_instruction.readme](Code_instruction.readme): 기존 코드별 상세 메모
- [PX4_MESSAGE_SYNC.md](PX4_MESSAGE_SYNC.md): PX4 메시지 동기화 및 검증 기록
- [px4_ros_com/README.md](px4_ros_com/README.md): PX4 ROS 2 통신 패키지 원본 안내
- [px4-offboard/README.md](px4-offboard/README.md): Python Offboard 예제 원본 안내
- [DynamixelSDK/README.md](DynamixelSDK/README.md): Dynamixel SDK 안내

