#include <rclcpp/rclcpp.hpp>
#include <mocap_vicon/ViconDriver.h>
int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("vicon");
  mocap::ViconDriver driver(node);
  if (!driver.init()) {
    RCLCPP_ERROR(node->get_logger(), "Initialization of the Vicon driver failed");
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  while (rclcpp::ok()) { driver.run(); executor.spin_some(); }
  driver.disconnect();
  rclcpp::shutdown();
  return 0;
}
