# Validation: CM4 + XC330 수정본

검증일: 2026-08-03

## 통과한 검사

### 1. DYNAMIXEL C++ 구문 및 SDK API

다음 파일을 C++17, `-Wall -Wextra -Wpedantic`, `-fsyntax-only`로 검사했습니다.

```text
quadrotor_controller/src/dynamixel_fix.cpp
quadrotor_controller/src/dynamixel_reboot.cpp
```

워크스페이스에 포함된 DYNAMIXEL SDK 헤더를 직접 사용했으며, ROS 2 타입은 정적 구문 확인용 최소 stub을 사용했습니다.

결과: **PASS**

참고: stub logger macro 때문에 사용되지 않은 파라미터 경고 2개가 발생했지만 실제 ROS 2 logger macro에서는 해당 파라미터를 사용합니다.

### 2. CMake 구성

`quadrotor_controller/CMakeLists.txt`를 의존 패키지용 최소 CMake config stub과 함께 configure했습니다.

결과: **PASS**

### 3. ROS 2 launch

다음 launch 파일을 Python 구문 검사하고, 최소 launch API stub으로 `generate_launch_description()`까지 호출했습니다.

```text
quadrotor_controller/launch/dynamixel_xc330.launch.py
px4_ros_com/launch/palletrone_cm4.launch.py
```

결과: **PASS**

### 4. XML/YAML

- 워크스페이스의 `package.xml` 12개 XML parse
- `quadrotor_controller/config/xc330_m288t.yaml` YAML parse
- 기존 launch YAML parse

결과: **PASS**

### 5. 쉘 스크립트

다음 파일을 `bash -n`으로 검사했습니다.

```text
scripts/build_cm4.sh
scripts/check_cm4_setup.sh
scripts/install_udev_rules.sh
scripts/start_px4_agent.sh
```

결과: **PASS**

### 6. udev rule

`udevadm verify`로 다음 파일을 검사했습니다.

```text
config/udev/99-dynamixel.rules
```

결과: **PASS**

### 7. 기존 핵심 제어 코드 보존

원본과 수정본의 SHA-256이 일치합니다.

```text
9c483af07f05bf224cab44781dbba38d21e9bd69a20141799c1daea0758d3a32  listen_and_speak_ros.cpp
2f1dea000bad4d0da98904c1ce366ae821fc5eefa90b5b17503dbc0756693618  custom_trajectory_generation.cpp
df3b3135ec8e3e628899602c7dc53dec240cb51dca7422b971fa4c987e05bd71  keyboard_teleop.cpp
```

결과: **PASS**

## 이 환경에서 수행하지 못한 검사

현재 수정 환경에는 다음 요소가 없으므로 실제 통합 시험은 수행하지 못했습니다.

- ROS 2 Humble 전체 설치와 `colcon`
- aarch64 Raspberry Pi CM4
- Pixhawk 6X 및 사용 중인 사용자 정의 PX4 펌웨어
- U2D2
- XC330-M288-T ID 1~4
- 실제 Palletrone 틸트 기구

따라서 CM4에서 다음 최종 검증이 필요합니다.

1. `./scripts/build_cm4.sh`
2. `torque_on_startup:=false`로 ID 1~4, model 1240 확인
3. `/servo_angle` 피드백 확인
4. 작은 각도 명령으로 `zero_ticks`와 `directions` 확인
5. MicroXRCEAgent 연결 후 `/fmu/*` 토픽 확인
6. 프로펠러 제거 상태에서 전체 노드 실행
7. 지상 고정 시험 후에만 비행 시험
