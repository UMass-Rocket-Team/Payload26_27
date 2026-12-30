#include <nav2_controller/controller_server.hpp>
#include <rover_map_bridge/goal_source.hpp>

class FixtureServer final : public nav2_controller::ControllerServer,
                            public rover_map_bridge::GoalSource {
 public:
  std::array<uint8_t, 16> currentGoal() const override {
    return action_server_ ? action_server_->get_current_goal_id() : std::array<uint8_t, 16>{};
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto server = std::make_shared<FixtureServer>();
  rclcpp::spin(server->get_node_base_interface());
  rclcpp::shutdown();
}
