#include <rclcpp/rclcpp.hpp>
#include "dynamixel_sdk/dynamixel_sdk.h"
#include <cstdio>
#include <cmath>
#include <chrono>
#include <algorithm>
#include <cstdint>
#include <limits>
#include <iostream>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"

#define DEVICENAME "/dev/ttyU2D2"
#define loop_hz 5000
#define BAUDRATE 1000000
#define PPR 4096
#define PROTOCOL_VERSION 2.0
#define ADDR_MODEL_NUMBER 0
#define ADDR_TORQUE_ENABLE 64
#define ADDR_HARDWARE_ERROR_STATUS 70
#define ADDR_GOAL_POSITION 116
#define ADDR_PRESENT_POSITION 132
#define ADDR_OPERATING_MODE 11
#define TORQUE_ENABLE 1
#define TORQUE_DISABLE 0
#define POSITION_CONTROL_MODE 3
#define XC330_M288_T_MODEL_NUMBER 1240
#define PI 3.14159265358979323846
#define DEG2RAD (PI / 180.0f)
#define RAD2DEG (180.0f / PI)




using namespace std::chrono_literals;

std::chrono::duration<float> delta_t;

//Timer------------------------------------------------
auto end  =std::chrono::high_resolution_clock::now();
auto start=std::chrono::high_resolution_clock::now();


namespace
{
constexpr uint32_t MIN_POSITION_TICK = 0;
constexpr uint32_t MAX_POSITION_TICK = PPR - 1;
constexpr size_t SERVO_COUNT = 4;

uint32_t clamp_tick(const int64_t tick)
{
  return static_cast<uint32_t>(std::clamp<int64_t>(
    tick, static_cast<int64_t>(MIN_POSITION_TICK), static_cast<int64_t>(MAX_POSITION_TICK)));
}
}


class DynamixelFix : public rclcpp::Node
{
public:
  DynamixelFix()
  : Node("DynamixelFix")
  {
    device_name_ = this->declare_parameter<std::string>("device_name", DEVICENAME);
    baudrate_ = this->declare_parameter<int>("baudrate", BAUDRATE);
    protocol_version_ = this->declare_parameter<double>("protocol_version", PROTOCOL_VERSION);
    update_rate_hz_ = this->declare_parameter<double>("update_rate_hz", 100.0);

    auto servo_ids_param = this->declare_parameter<std::vector<int64_t>>(
      "servo_ids", std::vector<int64_t>{1, 2, 3, 4});

    auto zero_ticks_param = this->declare_parameter<std::vector<int64_t>>(
      "zero_ticks", std::vector<int64_t>{2048, 2048, 2048, 2048});
    auto directions_param = this->declare_parameter<std::vector<int64_t>>(
      "directions", std::vector<int64_t>{1, 1, 1, 1});

    min_command_rad_ = this->declare_parameter<double>("min_command_rad", -PI);
    max_command_rad_ = this->declare_parameter<double>("max_command_rad", PI);

    torque_on_startup_ = this->declare_parameter<bool>("torque_on_startup", true);
    torque_off_on_shutdown_ = this->declare_parameter<bool>("torque_off_on_shutdown", true);
    hold_current_on_startup_ = this->declare_parameter<bool>("hold_current_on_startup", false);
    set_position_mode_ = this->declare_parameter<bool>("set_position_mode", true);
    strict_model_check_ = this->declare_parameter<bool>("strict_model_check", true);
    print_command_ticks_ = this->declare_parameter<bool>("print_command_ticks", false);


    validate_and_store_parameters(
      servo_ids_param, zero_ticks_param, directions_param);

    rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
    auto qos = rclcpp::QoS(rclcpp::QoSInitialization(qos_profile.history, 5), qos_profile);

    CONNECT_dynamixel();
    SET_dynamixel();

    _servo_angle_pub = this->create_publisher<std_msgs::msg::Float32MultiArray>(
      "servo_angle", 10);

    _servo_angle_cmd_sub = this->create_subscription<std_msgs::msg::Float32MultiArray>(
      "servo_angle_cmd", qos,
      [this](const std_msgs::msg::Float32MultiArray::UniquePtr msg) {
        servo_command_callback(*msg);
      });

    const auto timer_period = std::chrono::duration<double>(1.0 / update_rate_hz_);
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(timer_period),
      [this]() { READWRITE_dynamixel(); });

    RCLCPP_INFO(
      get_logger(),
      "XC330-M288-T driver ready: port=%s, baud=%d, servos=%zu, rate=%.1f Hz, torque=%s",
      device_name_.c_str(), baudrate_, ids_.size(), update_rate_hz_,
      torque_on_startup_ ? "ON" : "OFF");
  }

  ~DynamixelFix() override
  {
    KILL_dynamixel();
  }

private:
  void validate_and_store_parameters(
    const std::vector<int64_t> & servo_ids_param,
    const std::vector<int64_t> & zero_ticks_param,
    const std::vector<int64_t> & directions_param)
  {
    if (baudrate_ <= 0) {
      throw std::invalid_argument("baudrate must be positive");
    }
    if (std::abs(protocol_version_ - PROTOCOL_VERSION) > 1e-9) {
      throw std::invalid_argument("XC330-M288-T requires Dynamixel Protocol 2.0");
    }
    if (!std::isfinite(update_rate_hz_) || update_rate_hz_ <= 0.0 || update_rate_hz_ > 1000.0) {
      throw std::invalid_argument("update_rate_hz must be in (0, 1000]");
    }
    if (!std::isfinite(min_command_rad_) || !std::isfinite(max_command_rad_) ||
      min_command_rad_ >= max_command_rad_)
    {
      throw std::invalid_argument("min_command_rad must be smaller than max_command_rad");
    }
    if (servo_ids_param.size() != SERVO_COUNT) {
      throw std::invalid_argument("servo_ids must contain exactly 4 IDs");
    }

    std::set<int> unique_ids;
    for (const int64_t id64 : servo_ids_param) {
      if (id64 < 0 || id64 > 252) {
        throw std::invalid_argument("servo_ids must be in [0, 252]");
      }
      const int id = static_cast<int>(id64);
      if (!unique_ids.insert(id).second) {
        throw std::invalid_argument("servo_ids contains a duplicate ID");
      }
      ids_.push_back(static_cast<uint8_t>(id));
    }

    if (zero_ticks_param.size() != SERVO_COUNT) {
      throw std::invalid_argument("zero_ticks must contain exactly 4 values");
    }
    if (directions_param.size() != SERVO_COUNT) {
      throw std::invalid_argument("directions must contain exactly 4 values");
    }

    zero_ticks_.reserve(ids_.size());
    directions_.reserve(ids_.size());
    for (size_t i = 0; i < ids_.size(); ++i) {
      if (zero_ticks_param[i] < 0 || zero_ticks_param[i] > static_cast<int64_t>(MAX_POSITION_TICK)) {
        throw std::invalid_argument("zero_ticks values must be in [0, 4095]");
      }
      if (directions_param[i] != 1 && directions_param[i] != -1) {
        throw std::invalid_argument("directions values must be either 1 or -1");
      }
      zero_ticks_.push_back(static_cast<int32_t>(zero_ticks_param[i]));
      directions_.push_back(static_cast<int8_t>(directions_param[i]));
    }

    goal_ticks_.assign(ids_.size(), 2048);
    present_ticks_.assign(ids_.size(), 2048);
    model_numbers_.assign(ids_.size(), 0);
  }

  bool check_result(
    const uint8_t id,
    const int comm_result,
    const uint8_t dxl_error,
    const std::string & operation,
    const bool log_error = true) const
  {
    if (comm_result != COMM_SUCCESS) {
      if (log_error) {
        RCLCPP_ERROR(
          get_logger(), "ID %u %s failed: %s", id, operation.c_str(),
          packetHandler_->getTxRxResult(comm_result));
      }
      return false;
    }
    if (dxl_error != 0) {
      if (log_error) {
        RCLCPP_ERROR(
          get_logger(), "ID %u %s returned error: %s", id, operation.c_str(),
          packetHandler_->getRxPacketError(dxl_error));
      }
      return false;
    }
    return true;
  }

  void CONNECT_dynamixel()
  {
    portHandler_ = dynamixel::PortHandler::getPortHandler(device_name_.c_str());
    packetHandler_ = dynamixel::PacketHandler::getPacketHandler(protocol_version_);

    if (portHandler_ == nullptr || packetHandler_ == nullptr) {
      throw std::runtime_error("failed to create Dynamixel SDK handlers");
    }
    if (!portHandler_->openPort()) {
      throw std::runtime_error("failed to open " + device_name_);
    }
    port_open_ = true;

    if (!portHandler_->setBaudRate(baudrate_)) {
      portHandler_->closePort();
      port_open_ = false;
      throw std::runtime_error("failed to set Dynamixel baudrate");
    }
  }

  void SET_dynamixel()
  {
    for (size_t i = 0; i < ids_.size(); ++i) {
      const uint8_t id = ids_[i];
      uint8_t dxl_error = 0;
      uint16_t model_number = 0;
      const int comm_result = packetHandler_->ping(
        portHandler_, id, &model_number, &dxl_error);

      if (!check_result(id, comm_result, dxl_error, "ping")) {
        throw std::runtime_error("Dynamixel ping failed");
      }

      model_numbers_[i] = model_number;
      if (model_number != XC330_M288_T_MODEL_NUMBER) {
        const std::string message =
          "ID " + std::to_string(id) + " model=" + std::to_string(model_number) +
          ", expected XC330-M288-T model=1240";
        if (strict_model_check_) {
          throw std::runtime_error(message);
        }
        RCLCPP_WARN(get_logger(), "%s", message.c_str());
      }

      if (!set_torque(id, false, true)) {
        throw std::runtime_error("failed to disable Dynamixel torque");
      }

      if (set_position_mode_) {
        dxl_error = 0;
        const int mode_result = packetHandler_->write1ByteTxRx(
          portHandler_, id, ADDR_OPERATING_MODE, POSITION_CONTROL_MODE, &dxl_error);
        if (!check_result(id, mode_result, dxl_error, "set position mode")) {
          throw std::runtime_error("failed to set position control mode");
        }
      }


      uint32_t present_tick = 0;
      dxl_error = 0;
      const int read_result = packetHandler_->read4ByteTxRx(
        portHandler_, id, ADDR_PRESENT_POSITION, &present_tick, &dxl_error);
      if (!check_result(id, read_result, dxl_error, "read startup position")) {
        throw std::runtime_error("failed to read startup position");
      }

      present_tick = clamp_tick(static_cast<int64_t>(present_tick));
      present_ticks_[i] = present_tick;
      goal_ticks_[i] = hold_current_on_startup_ ? present_tick :
        RADIAN_TO_TICK(0.0, i);

      RCLCPP_INFO(
        get_logger(), "theta%zu -> ID %u, model=%u, startup_tick=%u, startup_angle=%.4f rad",
        i + 1, id, model_number, present_tick, TICK_TO_RADIAN(present_tick, i));
    }

    groupSyncWrite_ = std::make_unique<dynamixel::GroupSyncWrite>(
      portHandler_, packetHandler_, ADDR_GOAL_POSITION, 4);
    groupSyncRead_ = std::make_unique<dynamixel::GroupSyncRead>(
      portHandler_, packetHandler_, ADDR_PRESENT_POSITION, 4);

    for (const uint8_t id : ids_) {
      if (!groupSyncRead_->addParam(id)) {
        throw std::runtime_error("failed to add Dynamixel ID to GroupSyncRead");
      }
    }

    if (hold_current_on_startup_) {
      sync_write_goal_positions(goal_ticks_, true);
    }

    if (torque_on_startup_) {
      for (const uint8_t id : ids_) {
        if (!set_torque(id, true, true)) {
          throw std::runtime_error("failed to enable Dynamixel torque");
        }
      }
      torque_enabled_ = true;
    }

    initialized_ = true;
  }

  bool set_torque(const uint8_t id, const bool enable, const bool log_error)
  {
    uint8_t dxl_error = 0;
    const int comm_result = packetHandler_->write1ByteTxRx(
      portHandler_, id, ADDR_TORQUE_ENABLE,
      enable ? TORQUE_ENABLE : TORQUE_DISABLE, &dxl_error);
    return check_result(
      id, comm_result, dxl_error, enable ? "torque enable" : "torque disable", log_error);
  }

  void KILL_dynamixel()
  {
    if (timer_) {
      timer_->cancel();
    }

    if (!port_open_ || packetHandler_ == nullptr || portHandler_ == nullptr) {
      return;
    }

    if (torque_off_on_shutdown_) {
      for (const uint8_t id : ids_) {
        set_torque(id, false, false);
      }
      torque_enabled_ = false;
    }

    portHandler_->closePort();
    port_open_ = false;
  }

  uint32_t RADIAN_TO_TICK(const double goal_servo_ang, const size_t index) const
  {
    const double limited_angle = std::clamp(
      goal_servo_ang, min_command_rad_, max_command_rad_);
    const double ticks_per_radian = static_cast<double>(PPR) / (2.0 * PI);
    const double tick = static_cast<double>(zero_ticks_[index]) +
      static_cast<double>(directions_[index]) * limited_angle * ticks_per_radian;
    return clamp_tick(static_cast<int64_t>(std::llround(tick)));
  }

  float TICK_TO_RADIAN(const uint32_t tick, const size_t index) const
  {
    const double radians_per_tick = (2.0 * PI) / static_cast<double>(PPR);
    return static_cast<float>(
      static_cast<double>(directions_[index]) *
      (static_cast<double>(tick) - static_cast<double>(zero_ticks_[index])) *
      radians_per_tick);
  }

  void servo_command_callback(const std_msgs::msg::Float32MultiArray & msg)
  {
    if (msg.data.size() != SERVO_COUNT) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "servo_angle_cmd must contain exactly 4 values; received %zu",
        msg.data.size());
      return;
    }

    std::lock_guard<std::mutex> lock(command_mutex_);
    for (size_t i = 0; i < ids_.size(); ++i) {
      const double command = static_cast<double>(msg.data[i]);
      if (!std::isfinite(command)) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "servo_angle_cmd[%zu] is not finite; keeping the previous command", i);
        continue;
      }
      goal_ticks_[i] = RADIAN_TO_TICK(command, i);
    }
  }

  bool sync_write_goal_positions(
    const std::vector<uint32_t> & goal_ticks,
    const bool throw_on_error)
  {
    groupSyncWrite_->clearParam();

    for (size_t i = 0; i < ids_.size(); ++i) {
      const uint32_t tick = goal_ticks[i];
      uint8_t data[4] = {
        DXL_LOBYTE(DXL_LOWORD(tick)),
        DXL_HIBYTE(DXL_LOWORD(tick)),
        DXL_LOBYTE(DXL_HIWORD(tick)),
        DXL_HIBYTE(DXL_HIWORD(tick))};

      if (!groupSyncWrite_->addParam(ids_[i], data)) {
        if (throw_on_error) {
          throw std::runtime_error("failed to add Dynamixel goal to GroupSyncWrite");
        }
        return false;
      }
    }

    const int comm_result = groupSyncWrite_->txPacket();
    if (comm_result != COMM_SUCCESS) {
      if (throw_on_error) {
        throw std::runtime_error(
                std::string("GroupSyncWrite failed: ") +
                packetHandler_->getTxRxResult(comm_result));
      }
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000, "GroupSyncWrite failed: %s",
        packetHandler_->getTxRxResult(comm_result));
      return false;
    }
    return true;
  }

  void READWRITE_dynamixel()
  {
    if (!initialized_) {
      return;
    }

    std::vector<uint32_t> goal_ticks;
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      goal_ticks = goal_ticks_;
    }

    if (torque_enabled_) {
      sync_write_goal_positions(goal_ticks, false);
    }

    const int read_result = groupSyncRead_->txRxPacket();
    if (read_result == COMM_SUCCESS) {
      for (size_t i = 0; i < ids_.size(); ++i) {
        const uint8_t id = ids_[i];
        if (!groupSyncRead_->isAvailable(id, ADDR_PRESENT_POSITION, 4)) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Present Position is unavailable for ID %u", id);
          continue;
        }

        uint8_t dxl_error = 0;
        if (groupSyncRead_->getError(id, &dxl_error) && dxl_error != 0) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "ID %u sync-read error: %s", id,
            packetHandler_->getRxPacketError(dxl_error));
          continue;
        }

        present_ticks_[i] = clamp_tick(static_cast<int64_t>(
          groupSyncRead_->getData(id, ADDR_PRESENT_POSITION, 4)));
      }
    } else {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000, "GroupSyncRead failed: %s",
        packetHandler_->getTxRxResult(read_result));
    }

    if (print_command_ticks_) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "goal ticks: [%u, %u, %u, %u]",
        goal_ticks.size() > 0 ? goal_ticks[0] : 0,
        goal_ticks.size() > 1 ? goal_ticks[1] : 0,
        goal_ticks.size() > 2 ? goal_ticks[2] : 0,
        goal_ticks.size() > 3 ? goal_ticks[3] : 0);
    }

    std_msgs::msg::Float32MultiArray servo_angle;
    servo_angle.data.assign(SERVO_COUNT, 0.0f);
    for (size_t i = 0; i < ids_.size(); ++i) {
      servo_angle.data[i] = TICK_TO_RADIAN(present_ticks_[i], i);
    }

    this->_servo_angle_pub->publish(servo_angle);
  }

  std::string device_name_;
  int baudrate_{};
  double protocol_version_{};
  double update_rate_hz_{};
  double min_command_rad_{};
  double max_command_rad_{};
  bool torque_on_startup_{};
  bool torque_off_on_shutdown_{};
  bool hold_current_on_startup_{};
  bool set_position_mode_{};
  bool strict_model_check_{};
  bool print_command_ticks_{};
  bool initialized_{false};
  bool port_open_{false};
  bool torque_enabled_{false};

  std::vector<uint8_t> ids_;
  std::vector<int32_t> zero_ticks_;
  std::vector<int8_t> directions_;
  std::vector<uint16_t> model_numbers_;
  std::vector<uint32_t> goal_ticks_;
  std::vector<uint32_t> present_ticks_;

  std::mutex command_mutex_;

  dynamixel::PortHandler * portHandler_{nullptr};
  dynamixel::PacketHandler * packetHandler_{nullptr};
  std::unique_ptr<dynamixel::GroupSyncWrite> groupSyncWrite_;
  std::unique_ptr<dynamixel::GroupSyncRead> groupSyncRead_;

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr _servo_angle_pub;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr _servo_angle_cmd_sub;
};

int main(int argc, char **argv)
{
  std::cout << "Starting dynamixel_fix / dynamixel_xc330 node..." << std::endl;
  setvbuf(stdout, NULL, _IONBF, BUFSIZ);
  rclcpp::init(argc, argv);

  int return_code = 0;
  try {
    auto node = std::make_shared<DynamixelFix>();
    rclcpp::spin(node);
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("dynamixel_xc330"), "%s", error.what());
    return_code = 1;
  }

  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return return_code;
}
