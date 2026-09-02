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

// Must match the unused reference_mode selected by the PX4 DIRECT_COM_WRENCH firmware.
static constexpr uint8_t kReferenceComDirect{2};
static constexpr uint32_t kFlagRecoveryHold{1u << 20};
static constexpr uint32_t kFlagMobBaselinePending{1u << 21};
static constexpr uint32_t kHandoverReasonShift{24};

class TerminalGuard
{
public:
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
 * DIRECT_COM_WRENCH request-only keyboard node. The PX4 firmware owns all
 * admittance calculation and setpoint generation.
 *
 * Do not run this node together with palletrone_admittance_keyboard: both
 * publish to the same command topic.
 */
class DirectKeyboardNode : public rclcpp::Node
{
public:
	DirectKeyboardNode() : Node("palletrone_com_direct_admittance_keyboard")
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

		_heartbeat_timer = create_wall_timer(100ms, [this] {
			readKeyboard();
			publishCommand();
		});
		_display_timer = create_wall_timer(400ms, [this] { displayStatus(); });

		publishCommand();
		std::puts(
			"d : Direct CoM-wrench Admittance ON\n"
			"x : Admittance OFF\n"
			"r : reset when inactive\n"
			"q : Quit after sending OFF\n"
			"WARNING: Do not run palletrone_admittance_keyboard and\n"
			"         palletrone_com_direct_admittance_keyboard together.");
	}

	void stop()
	{
		_enable_requested = false;
		publishCommand();
		rclcpp::shutdown();
	}

private:
	void publishCommand()
	{
		Command command{};
		command.timestamp = static_cast<uint64_t>(get_clock()->now().nanoseconds() / 1000);
		command.sequence = _sequence++;
		command.reset_counter = _reset_counter;
		command.enable = _enable_requested;
		command.reference_mode = kReferenceComDirect;
		_command_pub->publish(command);
	}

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

	void handleKey(char key)
	{
		switch (key) {
		case 'd':
			requestOn();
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

	void requestOn()
	{
		if (!_enable_requested) {
			_enable_requested = true;
			RCLCPP_INFO(get_logger(), "Direct CoM-wrench Admittance: ON");
		}
	}

	void requestOff()
	{
		if (_enable_requested) {
			_enable_requested = false;
			RCLCPP_INFO(get_logger(), "Direct CoM-wrench Admittance: OFF");
		}
	}

	void requestReset()
	{
		const bool busy = _has_status &&
			(_status.state == Status::STATE_ACTIVE ||
			 _status.state == Status::STATE_HANDOVER_DECEL ||
			 _status.state == Status::STATE_RECOVERY_HOLD ||
			 _status.state == Status::STATE_RETURN_HOME);

		if (busy) {
			RCLCPP_WARN(get_logger(),
				"reset rejected while ACTIVE/HANDOVER_DECEL/RECOVERY_HOLD/RETURN_HOME");
			return;
		}

		++_reset_counter;
	}

	const char *stateName() const
	{
		static constexpr const char *names[] = {
			"DISABLED_HOLD", "WAIT_VALID", "WAIT_CONTACT", "BLEND_IN",
			"ACTIVE", "HANDOVER_DECEL", "FAULT_HOLD", "RECOVERY_HOLD", "RETURN_HOME"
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

	void displayStatus()
	{
		if (!_publisher_check_done) {
			_publisher_check_done = true;
			const auto publisher_count = count_publishers("/fmu/in/palletrone_admittance_command");

			if (publisher_count > 1) {
				RCLCPP_WARN(get_logger(),
					"command topic has %zu publishers; stop the other Admittance keyboard node",
					publisher_count);
			}
		}

		if (!_has_status) {
			std::printf("\rMode: DIRECT COM WRENCH | Request: %-3s | PX4 status: waiting",
				onOff(_enable_requested));
			std::fflush(stdout);
			return;
		}

		const bool force_valid = (_status.status_flags & Status::FLAG_FORCE_VALID) != 0;
		const bool torque_valid = (_status.status_flags & Status::FLAG_TORQUE_VALID) != 0;
		std::printf(
			"\033[2J\033[H"
			"Mode             : DIRECT COM WRENCH\n"
			"Request          : %s\n"
			"PX4 ref mode     : %u (%s)\n"
			"State            : %s\n"
			"Master/Command   : %s / %s\n"
			"Validity F/T     : %s / %s\n"
			"External wrench  : [%.2f, %.2f, %.2f, %.2f] [Fx,Fy,Fz,Tz]\n"
			"Adm velocity     : [%.3f, %.3f, %.3f, %.3f] [vx,vy,vz,yaw_rate]\n"
			"Offset xyz/yaw   : [%.3f, %.3f, %.3f, %.3f]\n"
			"Setpoint xyz/yaw : [%.3f, %.3f, %.3f, %.3f]\n"
			"Ownership A/H/H  : %s / %s / %s\n"
			"Recovery/Baseline: %s / %s\n"
			"Reason/Ownership : %s / %s\n"
			"Age cmd/MOB      : %.3f / %.3f s\n"
			"Flags            : 0x%08x\n",
			onOff(_enable_requested),
			static_cast<unsigned>(_status.reference_mode),
			_status.reference_mode == kReferenceComDirect ? "DIRECT" : "NOT DIRECT",
			stateName(),
			enabledDisabled(_status.master_enabled),
			_status.command_fresh ? "FRESH" : "STALE",
			validInvalid(force_valid), validInvalid(torque_valid),
			_status.external_wrench[0], _status.external_wrench[1],
			_status.external_wrench[2], _status.external_wrench[3],
			_status.effective_velocity_setpoint[0], _status.effective_velocity_setpoint[1],
			_status.effective_velocity_setpoint[2], _status.effective_yaw_rate_setpoint,
			_status.local_position_offset[0], _status.local_position_offset[1],
			_status.local_position_offset[2], _status.local_yaw_offset,
			_status.effective_position_setpoint[0], _status.effective_position_setpoint[1],
			_status.effective_position_setpoint[2], _status.effective_yaw_setpoint,
			yesNo(_status.active), yesNo(_status.handover_active), yesNo(_status.hold_latched),
			yesNo((_status.status_flags & kFlagRecoveryHold) != 0),
			yesNo((_status.status_flags & kFlagMobBaselinePending) != 0),
			handoverReasonName(), yesNo(_status.hold_latched),
			_status.command_age_s, _status.mob_age_s, _status.status_flags);
		std::fflush(stdout);
	}

	static const char *onOff(bool value) { return value ? "ON" : "OFF"; }
	static const char *yesNo(bool value) { return value ? "YES" : "NO"; }
	static const char *validInvalid(bool value) { return value ? "VALID" : "INVALID"; }
	static const char *enabledDisabled(bool value) { return value ? "enabled" : "disabled"; }

	rclcpp::Publisher<Command>::SharedPtr _command_pub;
	rclcpp::Subscription<Status>::SharedPtr _status_sub;
	rclcpp::TimerBase::SharedPtr _heartbeat_timer;
	rclcpp::TimerBase::SharedPtr _display_timer;
	Status _status{};
	bool _has_status{false};
	bool _enable_requested{false};
	bool _publisher_check_done{false};
	uint32_t _sequence{0};
	uint32_t _reset_counter{0};
};

static std::atomic<DirectKeyboardNode *> node_instance{nullptr};

static void signalHandler(int)
{
	if (auto *node = node_instance.load()) {
		node->stop();
	}
}

int main(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	TerminalGuard terminal;
	auto node = std::make_shared<DirectKeyboardNode>();
	node_instance = node.get();

	std::signal(SIGINT, signalHandler);
	std::signal(SIGTERM, signalHandler);
	std::signal(SIGHUP, signalHandler);

	rclcpp::spin(node);
	node_instance = nullptr;
	return 0;
}
