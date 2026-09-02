# CM4 + Pixhawk 6X + XC330-M288-T 변경 내역

## 목표

기존 LattePanda 탑재 Palletrone 코드를 Raspberry Pi CM4 Baseboard에서 실행할 수 있도록 옮기되, 비행 제어 알고리즘과 ROS/PX4 인터페이스는 가능한 한 변경하지 않는 것을 목표로 했습니다.

## 변경한 파일

### `quadrotor_controller/src/dynamixel_fix.cpp`

기존 토픽과 노드 역할은 유지하면서 DYNAMIXEL 통신부를 XC330-M288-T용으로 보강했습니다.

- `/dev/ttyU2D2`, 1 Mbps, Protocol 2.0 기본값 유지
- ID 1~4 기본 구성
- 선택적 payload ID 5 유지
- XC330-M288-T 모델 번호 1240 확인
- Position Control Mode 설정 시 Torque OFF 절차 추가
- 시작 위치 latch 및 hold 명령 추가
- 개별 Tx/Rx 대신 GroupSyncWrite/GroupSyncRead 적용
- 통신 및 상태 오류 처리 추가
- 명령 배열 길이와 유효 숫자 검사 추가
- 영점 tick, 방향, 각도 제한 파라미터화
- 종료 시 안전한 Torque OFF
- 기존 5원소 `servo_angle_cmd`/`servo_angle` 형식 유지
- 기존 주석 처리 payload PID 기능을 선택 파라미터로 보존

### `quadrotor_controller/CMakeLists.txt`

- 기존 실행 파일 `dynamixel_fix` 유지
- 동일 소스로 새 실행 파일 `dynamixel_xc330` 추가
- `launch/`, `config/` 설치 추가

### `quadrotor_controller/package.xml`

- XC330/CM4 구성을 설명하도록 메타데이터 보완
- launch 실행 의존성 추가

### `quadrotor_controller/config/xc330_m288t.yaml`

- XC330 ID, 영점, 방향, 토크, 모델 확인, payload 옵션 기본값 추가

### `quadrotor_controller/launch/dynamixel_xc330.launch.py`

- 장치명, baudrate, update rate, torque, payload, 모델 확인을 launch 인자로 제공
- ROS 2 launch의 파라미터 형식이 문자열로 잘못 전달되지 않도록 명시적 타입 변환 적용

### `px4_ros_com/launch/palletrone_cm4.launch.py`

- PX4 Agent 선택 실행
- XC330 드라이버 선택 실행
- 기존 `listen_and_speak_ros`, `custom_trajectory_generation` 실행
- 기존 `/data_logging_msg` rosbag 기록 기능 유지

### `px4_ros_com/package.xml`

- 통합 launch가 실행하는 `quadrotor_controller` 런타임 의존성 추가

### `quadrotor_controller/src/dynamixel_reboot.cpp`

- 기본 ID를 기존 선택적 payload까지 포함한 1~5에서 실제 기본 틸트 구성인 1~4로 변경
- `ids` 파라미터로 ID 5를 여전히 지정 가능

### `config/udev/99-dynamixel.rules`

- U2D2에 `/dev/ttyU2D2` 심볼릭 링크 생성
- `dialout`, mode, ModemManager 무시, FTDI latency 설정 포함

### `scripts/`

- `install_udev_rules.sh`: U2D2 rule 설치
- `start_px4_agent.sh`: PX4 serial Agent 실행
- `check_cm4_setup.sh`: 장치, 그룹, 실행 파일 점검
- `build_cm4.sh`: x86 빌드 산출물을 삭제하고 CM4에서 필요한 패키지만 다시 빌드

### 문서

- 루트 `README.md`: CM4 기준 설치/빌드/실행/안전 절차
- `Code_instruction.readme`: 빠른 실행 순서
- `VALIDATION_CM4_XC330.md`: 수행한 정적 검증 결과
- 기존 LattePanda 문서는 `docs/`에 보존

## 의도적으로 변경하지 않은 핵심 파일

다음 파일은 기존 비행 기능 보존을 위해 내용 변경 없이 유지했습니다.

```text
px4_ros_com/src/examples/listen_and_speak_ros/listen_and_speak_ros.cpp
px4_ros_com/src/examples/listen_and_speak_ros/custom_trajectory_generation.cpp
keyboard_teleop_v3/src/keyboard_teleop.cpp
```

검증 당시 SHA-256:

```text
9c483af07f05bf224cab44781dbba38d21e9bd69a20141799c1daea0758d3a32  listen_and_speak_ros.cpp
2f1dea000bad4d0da98904c1ce366ae821fc5eefa90b5b17503dbc0756693618  custom_trajectory_generation.cpp
df3b3135ec8e3e628899602c7dc53dec240cb51dca7422b971fa4c987e05bd71  keyboard_teleop.cpp
```

## 호환성 원칙

- CPU가 x86-64에서 aarch64로 바뀌어도 ROS 2 C++ 소스 자체는 동일하게 다시 컴파일할 수 있습니다.
- x86에서 생성한 `build/install/log`는 옮기지 않고 CM4에서 재생성합니다.
- PX4 사용자 정의 메시지는 현재 함께 사용하는 PX4 펌웨어와 동기화된 이 워크스페이스의 `px4_msgs`를 유지합니다.
- 기존 ROS 토픽 이름과 5원소 서보 명령/피드백 배열은 유지합니다.
- 하드웨어별 장치명과 서보 보정값은 소스 하드코딩 대신 파라미터로 변경했습니다.
