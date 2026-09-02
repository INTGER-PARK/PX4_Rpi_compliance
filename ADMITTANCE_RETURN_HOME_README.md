# CM4 Admittance RETURN_HOME 동기화

## 필요한 변경

PX4 펌웨어에 Admittance 정상 종료 후 최초 latch point로 5 cm/s 복귀하는 `RETURN_HOME` 상태가 추가되었다. CM4는 복귀 경로를 계산하지 않고 기존처럼 `enable=false` 명령만 보낸다. 속도와 setpoint ownership은 모두 PX4가 담당한다.

CM4에서 필요한 동기화는 다음과 같다.

- `px4_msgs/msg/PalletroneAdmittanceStatus.msg`에 `STATE_RETURN_HOME = 8` 추가
- COM/CONTACT 키보드와 DIRECT 키보드에서 state 8을 `RETURN_HOME`으로 표시
- `RETURN_HOME` 중 reset 거부
- DIRECT 키보드의 velocity 표시를 core velocity가 아닌 effective setpoint velocity로 변경하여 복귀 속도를 표시

message에 추가된 것은 `uint8` constant이며 serialized field 배열은 변경되지 않았다.

## 수동 반영용 파일별 변경 내용

### 1. px4_msgs/msg/PalletroneAdmittanceStatus.msg

`STATE_RECOVERY_HOLD` 바로 다음에 상태 상수를 한 줄 추가한다.

```text
uint8 STATE_RECOVERY_HOLD = 7
uint8 STATE_RETURN_HOME = 8
uint8 state
```

상수만 추가하므로 topic의 serialized field 크기와 순서는 변경되지 않는다.

### 2. px4_ros_com/src/palletrone_admittance_keyboard.cpp

`requestReset()`의 busy 조건에 복귀 상태를 추가한다.

```cpp
const bool busy = _has_status &&
	(_status.state == Status::STATE_ACTIVE ||
	 _status.state == Status::STATE_HANDOVER_DECEL ||
	 _status.state == Status::STATE_RECOVERY_HOLD ||
	 _status.state == Status::STATE_RETURN_HOME);
```

`stateName()`의 배열 마지막에 `RETURN_HOME`을 추가한다. 배열 index가 PX4 state 값과 같으므로 기존 순서를 바꾸면 안 된다.

```cpp
static constexpr const char *names[] = {
	"HOLD", "WAIT_VALID", "WAIT_CONTACT", "BLEND_IN",
	"ACTIVE", "HANDOVER", "FAULT", "RECOVERY_HOLD", "RETURN_HOME"
};
```

`displayStatus()`의 `Velocity xyz/r` 인자를 core state가 아닌 PX4가 실제 controller에 적용하는 effective velocity로 변경한다.

```cpp
_status.effective_velocity_setpoint[0],
_status.effective_velocity_setpoint[1],
_status.effective_velocity_setpoint[2],
_status.effective_yaw_rate_setpoint,
```

### 3. px4_ros_com/src/palletrone_com_direct_admittance_keyboard.cpp

DIRECT node에도 동일하게 다음 세 가지를 반영한다.

1. `requestReset()` busy 조건에 `Status::STATE_RETURN_HOME` 추가
2. `stateName()` 배열 마지막에 `"RETURN_HOME"` 추가
3. `displayStatus()`의 velocity 인자를 위의 `effective_velocity_setpoint[0..2]` 및 `effective_yaw_rate_setpoint`으로 변경

### 4. 변경하지 않는 파일

- `PalletroneAdmittanceCommand.msg`: 변경 없음
- `px4_ros_com/CMakeLists.txt`: 변경 없음
- launch file와 bag topic 목록: 변경 없음
- `x`, `q`, signal/EOF 처리: 기존 `enable=false` publish 로직을 그대로 사용

## 키와 terminal 종료 동작

- `x`: node는 계속 실행하며 `enable=false` heartbeat를 보낸다. PX4는 `REQUEST_OFF` 사유로 복귀한다.
- `q`: OFF를 한 번 publish하고 node를 종료한다. OFF packet이 전달되면 `REQUEST_OFF`, 전달되지 않아도 `PADM_CMD_TO` 후 `COMMAND_TIMEOUT`으로 동일한 복귀가 시작된다.
- terminal close, EOF/HUP, SIGINT/SIGTERM/SIGHUP: OFF publish를 시도하고 종료한다. 최종 fallback은 PX4 command timeout이다.
- process kill -9, CM4 전원 상실, DDS 단절: OFF publish가 불가능하므로 PX4가 heartbeat timeout으로 복귀를 시작한다.

Contact loss와 MOB invalid은 OFF/timeout과 다르며 `RETURN_HOME`을 시작하지 않는다.

## 최소 패키지 빌드

workspace root에서 다음 두 패키지만 빌드하면 된다. `colcon`이 package dependency를 파악하여 `px4_msgs`를 먼저 생성하고 `px4_ros_com`을 빌드한다.

```sh
cd ~/PX4-RPi-CM4-XC330-Palletrone
source /opt/ros/humble/setup.bash
colcon build --packages-select px4_msgs px4_ros_com
source ~/PX4-RPi-CM4-XC330-Palletrone/install/setup.bash
```

다른 패키지는 재빌드할 필요가 없다. 빌드 후 실행 파일은 다음 두 개이다.

```sh
ros2 run px4_ros_com palletrone_admittance_keyboard
ros2 run px4_ros_com palletrone_com_direct_admittance_keyboard
```

두 node는 같은 command topic을 publish하므로 동시에 실행하지 않는다.

실행 중 PX4 status에서 `RETURN_HOME`, `handover_active=YES`, 그리고 약 `0.050 m/s`의 effective xyz velocity를 확인한다.
