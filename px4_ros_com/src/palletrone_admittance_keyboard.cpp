#include <px4_msgs/msg/palletrone_admittance_command.hpp>
#include <px4_msgs/msg/palletrone_admittance_status.hpp>
#include <rclcpp/rclcpp.hpp>

#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <csignal>
#include <cstdio>

using Command = px4_msgs::msg::PalletroneAdmittanceCommand;
using Status = px4_msgs::msg::PalletroneAdmittanceStatus;
using namespace std::chrono_literals;

// status_flags diagnostics published by the matching PX4 firmware.
static constexpr uint32_t kFlagRecoveryHold{1u << 20};
static constexpr uint32_t kFlagMobBaselinePending{1u << 21};
static constexpr uint32_t kHandoverReasonShift{24};

/**
 * @brief 터미널을 즉시 키 입력 모드로 전환하고 종료 시 원래 설정을 복구.
 * 생성 시 canonical 입력과 echo를 끄므로 Enter 없이 키를 읽을 수 있다.
 * 객체 수명 종료 시 저장해 둔 termios 설정을 복구하는 RAII guard
 */
class TerminalGuard
{
public:
	/** @brief stdin이 터미널이면 현재 설정을 저장하고 non-canonical/no-echo 모드를 적용한다. */
	TerminalGuard()
	{
		_valid = isatty(STDIN_FILENO) && tcgetattr(STDIN_FILENO, &_original) == 0;

		if (_valid) {
			termios settings = _original;
			settings.c_lflag &= ~(ICANON | ECHO);
			settings.c_cc[VMIN] = 0;
			settings.c_cc[VTIME] = 0;
			tcsetattr(STDIN_FILENO, TCSANOW, &settings);
		}
	}

	/** @brief 설정 변경에 성공했던 경우 원래 터미널 설정을 복구. */
	~TerminalGuard()
	{
		if (_valid) {
			tcsetattr(STDIN_FILENO, TCSANOW, &_original);
		}
	}

private:
	termios _original{};
	bool _valid{false};
};

/**
 * @brief 키보드 요청 heartbeat를 PX4로 보내고 admittance 상태를 표시하는 ROS 2 node.
 *
 * 이 node는 키 입력을 enable/reset 요청으로
 * 변환하여 10 Hz로 publish하고, PX4가 판단한 실제 상태를 2.5 Hz로 표시.
 */
class KeyboardNode : public rclcpp::Node
{
public:
	/**
	 * @brief command publisher, status subscriber, heartbeat/display timer를 생성.
	 *
	 * 시작 상태는 항상 OFF이며 생성 직후 enable=false command를 한 번 publish.
	 */
	KeyboardNode() : Node("palletrone_admittance_keyboard")
	{
		const auto command_qos = rclcpp::QoS{rclcpp::KeepLast{1}}.reliable().durability_volatile();

		_command_pub = create_publisher<Command>(
			"/fmu/in/palletrone_admittance_command", command_qos);

		_status_sub = create_subscription<Status>(
			"/fmu/out/palletrone_admittance_status", rclcpp::SensorDataQoS{},
			[this](const Status::SharedPtr message) {
				_status = *message;
				_has_status = true;
			});

		// Poll the keyboard and publish the command heartbeat at 10 Hz.
		_heartbeat_timer = create_wall_timer(100ms, [this] {
			readKeyboard();
			publishCommand();
		});

		_display_timer = create_wall_timer(400ms, [this] { displayStatus(); });

		publishCommand();  // Node startup must always announce enable=false.
		std::puts("a : CoM-reference Admittance ON\n"
			  "c : Contact-frame Admittance ON\n"
			  "x : Admittance OFF\n"
			  "r : reset when inactive\n"
			  "q : off and quit");
	}

	/**
	 * @brief enable=false를 best-effort로 publish한 뒤 ROS를 종료.
	 *
	 * q 키, stdin EOF/HUP, SIGINT, SIGTERM, SIGHUP에서 공통으로 사용.
	 */
	void stop()
	{
		_enable_requested = false;
		publishCommand();
		rclcpp::shutdown();
	}

private:
	/**
	 * @brief 현재 요청 상태를 command topic으로 publish한다.
	 *
	 * sequence는 heartbeat마다 증가하고 reset_counter는 reset 요청이 있을 때만 증가한다.
	 * PX4는 ROS timestamp가 아닌 uORB 수신 시각을 command freshness 판단에 사용.
	 */
	void publishCommand()
	{
		Command command{};
		command.timestamp = static_cast<uint64_t>(get_clock()->now().nanoseconds() / 1000);
		command.sequence = _sequence++;
		command.reset_counter = _reset_counter;
		command.enable = _enable_requested;
		command.reference_mode = _reference_mode;
		_command_pub->publish(command);
	}

	/**
	 * @brief stdin을 blocking 없이 확인하고 준비된 키를 모두 처리한다.
	 *
	 * poll timeout이 0이므로 ROS timer executor를 막지 않는다. stdin HUP/EOF가 감지되면
	 * OFF command를 전송하고 종료한다.
	 */
	void readKeyboard()
	{
		pollfd stdin_event{STDIN_FILENO, POLLIN | POLLHUP, 0};

		if (poll(&stdin_event, 1, 0) <= 0) {
			return;
		}

		if (stdin_event.revents & POLLHUP) {
			stop();
			return;
		}

		char key{};

		while (::read(STDIN_FILENO, &key, 1) == 1) {
			handleKey(key);

			if (!rclcpp::ok()) {
				return;
			}
		}
	}

	/**
	 * @brief 한 개의 키를 enable, disable, reset 또는 quit 동작으로 변환.
	 * @param key stdin에서 읽은 문자
	 */
	void handleKey(char key)
	{
		switch (key) {
		case 'a':
			requestMode(Command::REFERENCE_COM);
			break;
		case 'c':
			requestMode(Command::REFERENCE_CONTACT);
			break;

		case 'x':
			requestOff();
			break;

		case 'r':
			requestReset();
			break;

		case 'q':
			requestOff();
			stop();
			break;

		default:
			break;
		}
	}
	
	void requestMode(uint8_t reference_mode)
	{
		if (_enable_requested) {
			if (_reference_mode != reference_mode){
				RCLCPP_WARN(get_logger(),
					"reference change ignored while request is active; press x first");
			}
			
			return;
		}
		
		_reference_mode = reference_mode;
		_enable_requested = true;
		RCLCPP_INFO(get_logger(), "Admittance request: %s reference",
			reference_mode == Command::REFERENCE_CONTACT ? "CONTACT" : "COM");
	}
	
	void requestOff()
	{
		if (_enable_requested){
			_enable_requested = false;
			RCLCPP_INFO(get_logger(), "Admittance request: OFF");
		}
	}
	
	/**
	 * @brief 허용된 상태에서 reset_counter를 한 번 증가.
	 * ACTIVE/HANDOVER 중에는 PX4 reference continuity를 보호하기 위해 reset을 거부.
	 * 동일 counter가 heartbeat로 반복되어도 PX4에서는 하나의 edge로 처리.
	 */
	void requestReset()
	{
		const bool busy = _has_status &&
			(_status.state == Status::STATE_ACTIVE ||
			 _status.state == Status::STATE_HANDOVER_DECEL ||
			 _status.state == Status::STATE_RECOVERY_HOLD ||
			 _status.state == Status::STATE_RETURN_HOME);

		if (busy) {
			RCLCPP_WARN(get_logger(), "reset rejected while ACTIVE/HANDOVER/RECOVERY_HOLD/RETURN_HOME");
			return;
		}

		++_reset_counter;  // PX4 handles this counter as an edge-triggered request.
	}

	/**
	 * @brief PX4 status의 숫자 state를 사람이 읽을 수 있는 이름으로 변환한다.
	 * @return 상태 이름 또는 정의되지 않은 값에 대한 "UNKNOWN"
	 */
	const char *stateName() const
	{
		static constexpr const char *names[] = {
			"HOLD", "WAIT_VALID", "WAIT_CONTACT", "BLEND_IN",
			"ACTIVE", "HANDOVER", "FAULT", "RECOVERY_HOLD", "RETURN_HOME"
		};

		return _status.state < (sizeof(names) / sizeof(names[0])) ? names[_status.state] : "UNKNOWN";
	}

	const char *handoverReasonName() const
	{
		static constexpr const char *names[] = {
			"NONE", "REQUEST_OFF", "COMMAND_TIMEOUT", "MOB_INVALID",
			"CONTACT_LOST", "MODE_LOST", "DISARMED", "SAFETY_INVALID"
		};
		const uint32_t reason = _status.status_flags >> kHandoverReasonShift;
		return reason < (sizeof(names) / sizeof(names[0])) ? names[reason] : "UNKNOWN";
	}

	/**
	 * @brief 최신 PX4 admittance 상태를 터미널에 출력한다.
	 *
	 * status 수신 전에는 요청 상태와 waiting 문구만 표시한다. status 수신 후에는 실제
	 * PX4 state, MOB/contact validity, wrench, admittance velocity 및 fault flags를 표시한다.
	 */
	void displayStatus() const
	{
		if (!_has_status) {
			std::printf("\rRequest: %-3s | PX4 status: waiting", onOff(_enable_requested));
			std::fflush(stdout);
			return;
		}

		std::printf(
			"\033[2J\033[H"
			"Request       : %s\n"
			"Reference     : %s\n"
			"PX4 State     : %s\n"
			"PADM master   : %s\n"
			"Command       : %s\n"
			"MOB Force/Tq  : %s / %s\n"
			"Contact       : %s\n"
			"Normal Force  : %.2f / %.2f N (error %.2f)\n"
			"Fx/Fy/Fz/Tz   : %.2f %.2f %.2f %.2f\n"
			"Velocity xyz/r: %.3f %.3f %.3f %.3f\n"
			"Handover/Hold : %s / %s\n"
			"Recovery/Base : %s / %s\n"
			"Reason/Owner  : %s / %s\n"
			"Flags         : 0x%08x\n",
			onOff(_enable_requested),
			_reference_mode == Command::REFERENCE_CONTACT ? "CONTACT" : "COM",
			stateName(),
			enabledDisabled(_status.master_enabled),
			_status.command_fresh ? "FRESH" : "STALE",
			validInvalid(_status.translation_valid),
			validInvalid(_status.yaw_valid),
			yesNo(_status.contact),
			_status.normal_force, _status.normal_force_desired, _status.normal_error,
			_status.external_wrench[0], _status.external_wrench[1],
			_status.external_wrench[2], _status.external_wrench[3],
			_status.effective_velocity_setpoint[0], _status.effective_velocity_setpoint[1],
			_status.effective_velocity_setpoint[2], _status.effective_yaw_rate_setpoint,
			yesNo(_status.handover_active), yesNo(_status.hold_latched),
			yesNo((_status.status_flags & kFlagRecoveryHold) != 0),
			yesNo((_status.status_flags & kFlagMobBaselinePending) != 0),
			handoverReasonName(), yesNo(_status.hold_latched),
			_status.status_flags);
		std::fflush(stdout);
	}

	/** @brief bool 값을 요청 상태 문자열 ON/OFF로 변환한다. */
	static const char *onOff(bool value) { return value ? "ON" : "OFF"; }
	/** @brief bool 값을 일반 상태 문자열 YES/NO로 변환한다. */
	static const char *yesNo(bool value) { return value ? "YES" : "NO"; }
	/** @brief bool 값을 validity 문자열 VALID/INVALID로 변환한다. */
	static const char *validInvalid(bool value) { return value ? "VALID" : "INVALID"; }
	/** @brief bool 값을 master switch 문자열 enabled/disabled로 변환한다. */
	static const char *enabledDisabled(bool value) { return value ? "enabled" : "disabled"; }

	// ROS 통신 객체와 주기 timer.
	rclcpp::Publisher<Command>::SharedPtr _command_pub;
	rclcpp::Subscription<Status>::SharedPtr _status_sub;
	rclcpp::TimerBase::SharedPtr _heartbeat_timer;
	rclcpp::TimerBase::SharedPtr _display_timer;

	// 마지막 PX4 status와 command heartbeat 상태.
	Status _status{};
	bool _has_status{false};
	bool _enable_requested{false};
	uint32_t _sequence{0};
	uint32_t _reset_counter{0};
	uint8_t _reference_mode{Command::REFERENCE_COM};
};

static std::atomic<KeyboardNode *> node_instance{nullptr};

/**
 * @brief 종료 signal을 KeyboardNode의 공통 OFF/종료 경로로 전달한다.
 * @param signal_number 수신한 POSIX signal 번호(동작 구분에는 사용하지 않음)
 */
static void signalHandler(int)
{
	if (auto *node = node_instance.load()) {
		node->stop();
	}
}

/**
 * @brief 터미널 guard와 ROS node를 생성하고 종료 signal handler를 등록한다.
 * @return 정상 종료 시 0
 */
int main(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	TerminalGuard terminal;
	auto node = std::make_shared<KeyboardNode>();
	node_instance = node.get();

	std::signal(SIGINT, signalHandler);
	std::signal(SIGTERM, signalHandler);
	std::signal(SIGHUP, signalHandler);

	rclcpp::spin(node);
	node_instance = nullptr;
	return 0;
}
