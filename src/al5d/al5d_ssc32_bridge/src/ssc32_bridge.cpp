// Drives the real AL5D arm from the arm command topic, through its SSC-32U servo controller:
//   std_msgs/Float64MultiArray [Joint1 .. Joint5 (rad), Gripper (m)] on <command_topic>
//     -> servo pulses with module 4's calibration file -> "#<ch>P<pulse>S<speed>" on <port>
// and, optionally, publishes the pulses the board reports as sensor_msgs/JointState.
// See servo_conversion.hpp for the conversion and the README for the parameters.
#include <array>
#include <chrono>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

#include "al5d_ssc32_bridge/robot_config.hpp"
#include "al5d_ssc32_bridge/serial_port.hpp"
#include "al5d_ssc32_bridge/servo_conversion.hpp"

namespace al5d_ssc32_bridge
{

using namespace std::chrono_literals;

class Ssc32Bridge : public rclcpp::Node
{
public:
  Ssc32Bridge()
  : rclcpp::Node("ssc32_bridge")
  {
    const auto config_name = declare_parameter<std::string>("config", "robot_3_config.txt");
    port_name_ = declare_parameter<std::string>("port", "/dev/ttyUSB0");
    const auto speed = declare_parameter<int>("speed", 0);
    const auto command_topic = declare_parameter<std::string>(
      "command_topic", "/lynxmotion_al5d/joints_positions/commands");
    const auto joint_states_topic = declare_parameter<std::string>(
      "joint_states_topic", "/al5d_real/joint_states");
    const auto joint_states_rate = declare_parameter<double>("joint_states_rate", 2.0);
    const auto send_rate = declare_parameter<double>("send_rate", 10.0);
    rounding_ = declare_parameter<bool>("module4_rounding", false) ?
      Rounding::Module4 : Rounding::Calibrated;

    if (!(send_rate > 0.0) || !(joint_states_rate >= 0.0)) {
      throw std::runtime_error("send_rate must be positive and joint_states_rate not negative");
    }
    send_period_ = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(1.0 / send_rate));

    const std::string path = resolveConfigPath(config_name);
    std::string error;
    if (!loadRobotConfig(path, config_, error)) {
      throw std::runtime_error("robot configuration: " + error);
    }
    if (config_.simulator) {
      RCLCPP_WARN(
        get_logger(), "%s says SIMULATOR TRUE: it is meant for the simulator, not for a real arm",
        path.c_str());
    }
    speed_ = speed > 0 ? static_cast<int>(speed) : config_.speed;

    RCLCPP_INFO(
      get_logger(), "Robot configuration %s: channels %s, HOME %s, DEGREE %s, %s wrist",
      path.c_str(), list(config_.channel).c_str(), list(config_.home).c_str(),
      list(config_.degree).c_str(), config_.lightweight_wrist ? "lightweight" : "heavy-duty");
    RCLCPP_INFO(
      get_logger(), "Speed %d us/s (gripper %d us/s), at most %.1f commands per second, %s",
      speed_, 2 * speed_, send_rate,
      rounding_ == Rounding::Module4 ? "module 4's rounding" : "calibrated rounding");

    if (!port_.open(port_name_, config_.baud, error)) {
      throw std::runtime_error(
              error + " (is the USB device attached to WSL with usbipd, and is nothing else "
              "using the port?)");
    }
    RCLCPP_INFO(get_logger(), "Opened %s at %d baud", port_name_.c_str(), config_.baud);
    std::this_thread::sleep_for(100ms);
    port_.discardInput();
    checkBoard();

    sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      command_topic, 10,
      [this](const std_msgs::msg::Float64MultiArray & msg) {onCommand(msg.data);});
    send_timer_ = create_wall_timer(send_period_, [this]() {send();});
    if (joint_states_rate > 0.0) {
      state_pub_ = create_publisher<sensor_msgs::msg::JointState>(joint_states_topic, 10);
      state_timer_ = create_wall_timer(
        std::chrono::duration<double>(1.0 / joint_states_rate), [this]() {publishJointStates();});
    }
    RCLCPP_INFO(
      get_logger(), "Waiting for commands on %s; nothing is sent before the first one",
      command_topic.c_str());
  }

private:
  template<typename Array>
  static std::string list(const Array & values)
  {
    std::string text;
    for (const auto & v : values) {
      std::ostringstream item;
      item << v;
      text += (text.empty() ? "" : " ") + item.str();
    }
    return text;
  }

  /// QP<channel>: the board answers with one byte, the pulse divided by 10. std::nullopt if it
  /// does not answer.
  std::optional<int> queryPulse(int servo)
  {
    port_.discardInput();
    std::string error;
    if (!port_.write("QP" + std::to_string(config_.channel[servo]) + "\r", error)) {
      return std::nullopt;
    }
    const std::string answer = port_.read(1, kReplyTimeout);
    if (answer.size() != 1) {
      return std::nullopt;
    }
    return static_cast<unsigned char>(answer[0]) * 10;
  }

  /// After power-up a servo that was never commanded reads 0, and sometimes 2550 (byte 255)
  static bool plausible(int pulse) {return pulse >= kMinPulse && pulse <= kMaxPulse;}

  void checkBoard()
  {
    std::string error;
    std::string version;
    if (port_.write("VER\r", error)) {
      version = port_.readUntilIdle(50ms, 500ms);
    }
    while (!version.empty() && (version.back() == '\r' || version.back() == '\n')) {
      version.pop_back();
    }
    if (version.empty()) {
      RCLCPP_WARN(get_logger(), "The board did not answer VER");
    } else {
      RCLCPP_INFO(get_logger(), "Board firmware: %s", version.c_str());
    }

    std::string answered, unanswered, never_moved;
    for (int i = 0; i < kServoCount; ++i) {
      const auto pulse = queryPulse(i);
      const std::string servo = std::string(jointNames()[i]) + " (channel " +
        std::to_string(config_.channel[i]) + ")";
      if (!pulse) {
        unanswered += (unanswered.empty() ? "" : ", ") + servo;
      } else if (!plausible(*pulse)) {
        never_moved += (never_moved.empty() ? "" : ", ") + servo + " reads " +
          std::to_string(*pulse) + " us";
        full_speed_[i] = true;
      } else {
        answered += (answered.empty() ? "" : ", ") + servo + " " + std::to_string(*pulse) + " us";
      }
    }
    if (!answered.empty()) {
      RCLCPP_INFO(get_logger(), "Servo positions now: %s", answered.c_str());
    }
    if (!unanswered.empty()) {
      RCLCPP_WARN(
        get_logger(), "No answer to QP for %s: is the board powered, and is %s its port?",
        unanswered.c_str(), port_name_.c_str());
    }
    if (!never_moved.empty()) {
      RCLCPP_WARN(
        get_logger(), "%s: the board has not positioned these servos since it was powered up, so "
        "the first command moves them AT FULL SPEED, whatever the speed setting. Keep clear of the "
        "arm.", never_moved.c_str());
    }
  }

  void onCommand(const std::vector<double> & command)
  {
    const auto converted = commandToPulses(command, config_, rounding_);
    if (!converted) {
      const std::string problem = command.size() == kServoCount ?
        "with a value that is not finite" : "with " + std::to_string(command.size()) + " values";
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Ignoring a command %s: expected six finite values [Joint1 .. Joint5 (rad), Gripper (m)]",
        problem.c_str());
      return;
    }
    if (!converted->clamped.empty()) {
      std::string notes;
      for (const auto & note : converted->clamped) {
        notes += (notes.empty() ? "" : "; ") + note;
      }
      const auto now = std::chrono::steady_clock::now();
      if (notes != last_notes_ || now - last_notes_time_ > 2s) {
        RCLCPP_WARN(get_logger(), "%s", notes.c_str());
        last_notes_ = notes;
        last_notes_time_ = now;
      }
    } else {
      last_notes_.clear();
    }
    target_ = converted->pulses;
    send();
  }

  /// Sends the servos whose target changed, unless the last command went out less than a send
  /// period ago: the send timer then sends the latest target.
  void send()
  {
    if (!target_) {
      return;
    }
    std::vector<int> changed;
    for (int i = 0; i < kServoCount; ++i) {
      if (!sent_[i] || *sent_[i] != (*target_)[i]) {
        changed.push_back(i);
      }
    }
    const auto now = std::chrono::steady_clock::now();
    if (changed.empty() || (last_send_ && now - *last_send_ < send_period_)) {
      return;
    }
    const std::string line = formatMove(changed, *target_, config_, speed_);
    std::string full_speed;
    for (int i : changed) {
      if (full_speed_[i]) {
        full_speed += std::string(full_speed.empty() ? "" : ", ") + jointNames()[i];
      }
    }
    if (!full_speed.empty()) {
      RCLCPP_WARN(get_logger(), "First command for %s: at full speed", full_speed.c_str());
    }
    std::string error;
    if (!port_.write(line, error)) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "%s", error.c_str());
      return;
    }
    if (!last_send_) {
      RCLCPP_INFO(get_logger(), "First command:%s", line.substr(0, line.size() - 1).c_str());
    } else {
      RCLCPP_DEBUG(get_logger(), "Sent:%s", line.substr(0, line.size() - 1).c_str());
    }
    for (int i : changed) {
      sent_[i] = (*target_)[i];
      full_speed_[i] = false;
    }
    last_send_ = now;
  }

  void publishJointStates()
  {
    std::array<int, kServoCount> pulses = config_.home;
    std::array<bool, kServoCount> known{};
    bool answered = false;
    for (int i = 0; i < kServoCount; ++i) {
      const auto pulse = queryPulse(i);
      answered = answered || pulse.has_value();
      if (pulse && plausible(*pulse)) {
        pulses[i] = *pulse;
        known[i] = true;
      }
    }
    if (!answered) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000, "The board does not answer the position queries");
      return;
    }
    const auto command = pulsesToCommand(pulses, config_, rounding_);
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = now();
    for (int i = 0; i < kServoCount; ++i) {
      if (known[i]) {
        msg.name.push_back(jointNames()[i]);
        msg.position.push_back(command[i]);
      }
    }
    if (!msg.name.empty()) {
      state_pub_->publish(msg);
    }
  }

  static constexpr std::chrono::milliseconds kReplyTimeout{200};

  RobotConfig config_;
  Rounding rounding_{Rounding::Calibrated};
  std::string port_name_;
  int speed_{0};
  SerialPort port_;
  std::chrono::steady_clock::duration send_period_{};

  std::optional<std::array<int, kServoCount>> target_;
  std::array<std::optional<int>, kServoCount> sent_{};
  std::array<bool, kServoCount> full_speed_{};
  std::optional<std::chrono::steady_clock::time_point> last_send_;
  std::string last_notes_;
  std::chrono::steady_clock::time_point last_notes_time_{};

  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr state_pub_;
  rclcpp::TimerBase::SharedPtr send_timer_;
  rclcpp::TimerBase::SharedPtr state_timer_;
};

}  // namespace al5d_ssc32_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int status = 0;
  try {
    // The node (and with it the serial port, which restores its settings) is destroyed when this
    // block ends: after Ctrl-C or SIGTERM too, because rclcpp turns them into a shutdown.
    auto node = std::make_shared<al5d_ssc32_bridge::Ssc32Bridge>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("ssc32_bridge"), "%s", e.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
