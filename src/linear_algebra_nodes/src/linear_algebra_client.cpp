#include "linear_algebra_client.hpp"

using SolveLS = linear_algebra_service::srv::SolveLeastSquares;

LinearAlgebraClientNode::LinearAlgebraClientNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("linear_algebra_client", options)
{
  RCLCPP_INFO(this->get_logger(), "LinearAlgebraClientNode started (stub).");

  client_ = this->create_client<SolveLS>("solve_least_squares");

  // TODO: Step 2 logic:
  //  - load A, b from YAML
  //  - send service request
  //  - receive response and publish x
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LinearAlgebraClientNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
