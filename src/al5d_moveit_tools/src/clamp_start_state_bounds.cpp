// al5d_moveit_tools/ClampStartStateBounds: a MoveIt 2 planning request adapter that moves start
// state joint positions that are only slightly outside their bounds onto the bound.
//
// MoveIt 2.12's CheckStartStateBounds only checks (MoveIt 1's FixStartStateBounds is gone), so a
// start state that is out of bounds by any amount, even 1e-17 m, fails the plan with
// "Joint '...' from the starting state is outside bounds". In Gazebo the measured joint positions
// can end a hair outside MoveIt's bounds (joint_limits_gz.yaml), so gazebo.launch.py puts this
// adapter in front of CheckStartStateBounds. Excursions larger than max_error are left alone, so
// CheckStartStateBounds still rejects a start state that is really out of bounds.
//
// Only the planning group's active joints are looked at (CheckStartStateBounds checks the group's).
//
// Parameter (in the pipeline's namespace, e.g. ompl.clamp_start_state_bounds.max_error):
//   clamp_start_state_bounds.max_error [0.002]   largest excursion that is clamped [rad or m]

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include <moveit/planning_interface/planning_request_adapter.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

namespace al5d_moveit_tools
{
class ClampStartStateBounds : public planning_interface::PlanningRequestAdapter
{
public:
  void initialize(const rclcpp::Node::SharedPtr & node, const std::string & parameter_namespace) override
  {
    const std::string name = parameter_namespace + ".clamp_start_state_bounds.max_error";
    if (!node->has_parameter(name)) {
      node->declare_parameter<double>(name, max_error_);
    }
    max_error_ = node->get_parameter(name).as_double();
    logger_ = node->get_logger().get_child("clamp_start_state_bounds");
    RCLCPP_INFO(logger_, "ClampStartStateBounds: max_error = %g (%s)", max_error_, name.c_str());
  }

  [[nodiscard]] std::string getDescription() const override {return "ClampStartStateBounds";}

  [[nodiscard]] moveit::core::MoveItErrorCode adapt(
    const planning_scene::PlanningSceneConstPtr & planning_scene,
    planning_interface::MotionPlanRequest & req) const override
  {
    // The start state the pipeline plans from: the current state, overlaid with the request's.
    moveit::core::RobotState state = planning_scene->getCurrentState();
    moveit::core::robotStateMsgToRobotState(planning_scene->getTransforms(), req.start_state, state);

    // The joints CheckStartStateBounds checks: the planning group's, or all if there is no such group.
    const auto & model = state.getRobotModel();
    const auto & joints = model->hasJointModelGroup(req.group_name) ?
      model->getJointModelGroup(req.group_name)->getActiveJointModels() : model->getActiveJointModels();
    for (const moveit::core::JointModel * jm : joints) {
      const double * pos = state.getJointPositions(jm);
      if (jm->satisfiesPositionBounds(pos)) {
        continue;
      }
      if (!jm->satisfiesPositionBounds(pos, max_error_)) {
        continue;  // really out of bounds: left to CheckStartStateBounds
      }
      std::vector<double> clamped(pos, pos + jm->getVariableCount());
      jm->enforcePositionBounds(clamped.data());
      const auto & names = jm->getVariableNames();
      for (size_t v = 0; v < names.size(); ++v) {
        const auto & b = jm->getVariableBounds(names[v]);
        RCLCPP_INFO(
          logger_, "start state: '%s' = %.17g is %.3g outside [%g, %g], set to %.17g",
          names[v].c_str(), pos[v], std::max(b.min_position_ - pos[v], pos[v] - b.max_position_),
          b.min_position_, b.max_position_, clamped[v]);
        setInMessage(req.start_state.joint_state, names[v], clamped[v]);
      }
    }
    return moveit::core::MoveItErrorCode(moveit_msgs::msg::MoveItErrorCodes::SUCCESS, "", getDescription());
  }

private:
  // Set one joint position in the request's joint_state, adding the joint if it is not there.
  static void setInMessage(sensor_msgs::msg::JointState & js, const std::string & name, double value)
  {
    const auto it = std::find(js.name.begin(), js.name.end(), name);
    if (it != js.name.end()) {
      const auto i = static_cast<size_t>(std::distance(js.name.begin(), it));
      if (i < js.position.size()) {
        js.position[i] = value;
        return;
      }
    }
    const size_t n = js.name.size();
    if (js.position.size() != n) {
      return;  // malformed message: leave it to the other adapters
    }
    js.name.push_back(name);
    js.position.push_back(value);
    if (js.velocity.size() == n) {js.velocity.push_back(0.0);}
    if (js.effort.size() == n) {js.effort.push_back(0.0);}
  }

  double max_error_{0.002};
  rclcpp::Logger logger_{rclcpp::get_logger("clamp_start_state_bounds")};
};
}  // namespace al5d_moveit_tools

PLUGINLIB_EXPORT_CLASS(al5d_moveit_tools::ClampStartStateBounds, planning_interface::PlanningRequestAdapter)
