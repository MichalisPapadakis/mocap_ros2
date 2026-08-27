#include <rclcpp/rclcpp.hpp>
#include <mocap_qualisys/QualisysDriver.h>
int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("qualisys");
  mocap::QualisysDriver driver(node);
  if (!driver.init()) {
    RCLCPP_ERROR(node->get_logger(), "Initialization of the Qualisys driver failed");
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  bool status = true;
  while (rclcpp::ok() && status) { status = driver.run(); executor.spin_some(); }
  rclcpp::shutdown();
  return 0;
}
