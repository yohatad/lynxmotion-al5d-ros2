// gz_finger_relay: drives the two Little Grip fingers in Gazebo from the "Gripper" joint.
//
// In the MoveIt model the fingers are mimic joints of "Gripper" (finger = 0.015875 - 0.5 * Gripper),
// so MoveIt trajectories carry only "Gripper". The Gazebo URDF (use_sim:=true) has no mimic tags
// and every finger is its own position-commanded joint. This node reads the simulated Gripper
// position from joint_states and sends the matching finger positions to a
// ForwardCommandController (finger_controller), at most every `period_ms`.
//
// Finger targets are kept `margin` inside the finger joint limits: in gz sim (DART) a joint that is
// commanded exactly onto its limit can stay stuck there (al5d_moveit report, section 12).
//
// Parameters (defaults in brackets):
//   joint_states_topic  [/lynxmotion_al5d/joint_states]
//   command_topic       [/lynxmotion_al5d/finger_controller/commands]
//   gripper_joint       [Gripper]
//   finger_joints       [right_finger_joint, left_finger_joint]   order of finger_controller's joints
//   multiplier, offset  [-0.5, 0.015875]                           the URDF mimic relation
//   lower, upper        [0.0, 0.012375]                            finger joint limits [m]
//   margin              [0.00005]                                  [m]
//   period_ms           [5]

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

class GzFingerRelay : public rclcpp::Node
{
public:
  GzFingerRelay()
  : rclcpp::Node("gz_finger_relay")
  {
    const auto js_topic = declare_parameter<std::string>("joint_states_topic", "/lynxmotion_al5d/joint_states");
    const auto cmd_topic =
      declare_parameter<std::string>("command_topic", "/lynxmotion_al5d/finger_controller/commands");
    gripper_ = declare_parameter<std::string>("gripper_joint", "Gripper");
    fingers_ = declare_parameter<std::vector<std::string>>(
      "finger_joints", std::vector<std::string>{"right_finger_joint", "left_finger_joint"});
    multiplier_ = declare_parameter<double>("multiplier", -0.5);
    offset_ = declare_parameter<double>("offset", 0.015875);
    const double lower = declare_parameter<double>("lower", 0.0);
    const double upper = declare_parameter<double>("upper", 0.012375);
    const double margin = declare_parameter<double>("margin", 0.00005);
    lo_ = lower + margin;
    hi_ = upper - margin;
    period_ = std::chrono::milliseconds(declare_parameter<int>("period_ms", 5));

    pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(cmd_topic, 10);
    sub_ = create_subscription<sensor_msgs::msg::JointState>(
      js_topic, rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::JointState & msg) { onJointState(msg); });
    RCLCPP_INFO(
      get_logger(), "fingers = clamp(%g + %g * %s, %.6f, %.6f), from %s to %s", offset_, multiplier_,
      gripper_.c_str(), lo_, hi_, js_topic.c_str(), cmd_topic.c_str());
  }

private:
  void onJointState(const sensor_msgs::msg::JointState & msg)
  {
    const auto now = std::chrono::steady_clock::now();
    if (now - last_pub_ < period_) {
      return;
    }
    const auto it = std::find(msg.name.begin(), msg.name.end(), gripper_);
    if (it == msg.name.end()) {
      return;
    }
    const auto i = static_cast<size_t>(std::distance(msg.name.begin(), it));
    if (i >= msg.position.size() || !std::isfinite(msg.position[i])) {
      return;
    }
    const double finger = std::clamp(offset_ + multiplier_ * msg.position[i], lo_, hi_);
    std_msgs::msg::Float64MultiArray out;
    out.data.assign(fingers_.size(), finger);
    pub_->publish(out);
    last_pub_ = now;
  }

  std::string gripper_;
  std::vector<std::string> fingers_;
  double multiplier_{-0.5}, offset_{0.015875}, lo_{0.0}, hi_{0.0};
  std::chrono::milliseconds period_{5};
  std::chrono::steady_clock::time_point last_pub_{};
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GzFingerRelay>());
  rclcpp::shutdown();
  return 0;
}
