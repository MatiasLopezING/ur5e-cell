// Reports how freely the UR5e's tool can move in whatever configuration the
// arm is currently in.
//
// Why this node exists: a motion planner working in joint space will happily
// route the arm through a configuration where the Jacobian loses rank. Nothing
// goes wrong while the arm is merely following joint positions, but any
// Cartesian move from there -- a straight-line approach, a descent onto a part,
// anything driven through the inverse Jacobian -- asks for joint speeds that
// run away. Publishing the measure continuously makes that visible before it
// is a problem, and gives the task layer a number to refuse a bad grasp on.

#include "cell_kinematics/metrics.hpp"
#include "cell_kinematics/ur_kinematics.hpp"
#include "cell_kinematics/msg/manipulability.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <memory>
#include <string>

namespace cell_kinematics
{

class ManipulabilityNode : public rclcpp::Node
{
public:
  ManipulabilityNode()
  : Node("manipulability_node")
  {
    tf_prefix_ = declare_parameter<std::string>("tf_prefix", "");
    threshold_ = declare_parameter<double>("singularity_threshold", 0.02);

    publisher_ = create_publisher<msg::Manipulability>("~/manipulability", rclcpp::QoS(10));
    subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", rclcpp::QoS(10),
      [this](const sensor_msgs::msg::JointState::ConstSharedPtr state) {onJointState(state);});

    RCLCPP_INFO(
      get_logger(), "Watching the UR5e Jacobian; warning below a manipulability of %.4f",
      threshold_);
  }

private:
  void onJointState(const sensor_msgs::msg::JointState::ConstSharedPtr state)
  {
    JointVector q{};
    if (!reorderJoints(state->name, state->position, tf_prefix_, q)) {
      // Other publishers (a gripper, for instance) may share the topic and
      // carry none of the arm's joints. That is not an error worth shouting
      // about on every message.
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000,
        "No complete set of UR5e arm joints on 'joint_states' yet");
      return;
    }

    const Jacobian jacobian = geometricJacobian(kUr5eDh, q);

    msg::Manipulability out;
    // joint_state_broadcaster always stamps its messages, but a bag replayed
    // without /clock, or a hand-published message, can arrive with a zero
    // stamp. Fall back to our own clock so the output is never stamped at the
    // epoch. Written as an if rather than a ternary: rclcpp::Time and
    // builtin_interfaces::msg::Time each convert to the other, which makes a
    // ternary between them ambiguous.
    if (state->header.stamp.sec == 0 && state->header.stamp.nanosec == 0) {
      out.header.stamp = now();
    } else {
      out.header.stamp = state->header.stamp;
    }
    out.header.frame_id = tf_prefix_ + "base_link";
    for (std::size_t i = 0; i < 6; ++i) {
      out.joint_positions[i] = q[i];
    }
    out.yoshikawa = yoshikawa(jacobian);
    out.determinant = determinant(jacobian);
    out.condition_number = conditionNumber(jacobian);
    out.singularity_threshold = threshold_;
    out.near_singular = out.yoshikawa < threshold_;

    publisher_->publish(out);

    if (out.near_singular) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Close to a singularity: manipulability %.5f, condition number %.1f. "
        "A Cartesian move from here will ask for very large joint speeds.",
        out.yoshikawa, out.condition_number);
    }
  }

  std::string tf_prefix_;
  double threshold_{0.02};
  rclcpp::Publisher<msg::Manipulability>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;
};

}  // namespace cell_kinematics

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cell_kinematics::ManipulabilityNode>());
  rclcpp::shutdown();
  return 0;
}
