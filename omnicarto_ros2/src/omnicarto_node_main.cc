#include <memory>

#include <lifecycle_msgs/msg/state.hpp>
#include <lifecycle_msgs/msg/transition.hpp>
#include <rclcpp/rclcpp.hpp>

#include "omnicarto_ros2/omnicarto_node.h"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  auto node = std::make_shared<omnicarto_ros2::OmniCartoNode>(options);

  const bool autostart = node->declare_parameter<bool>("autostart", false);
  if (autostart) {
    if (node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE).id() ==
        lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
      node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE);
    }
  }

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, 4);
  executor.add_node(node->get_node_base_interface());
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
