#include "linear_algebra_server.hpp"

using SolveLS = linear_algebra_service::srv::SolveLeastSquares;

LinearAlgebraServerNode::LinearAlgebraServerNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("linear_algebra_server", options)
{
  RCLCPP_INFO(this->get_logger(), "LinearAlgebraServerNode started (stub).");

  service_ = this->create_service<SolveLS>(
    "solve_least_squares",
    std::bind(
      &LinearAlgebraServerNode::handle_request,
      this,
      std::placeholders::_1,
      std::placeholders::_2));
}

void LinearAlgebraServerNode::handle_request(
  const std::shared_ptr<SolveLS::Request> /*request*/,
  std::shared_ptr<SolveLS::Response> response)
{
  RCLCPP_INFO(this->get_logger(), "Received SolveLeastSquares request (stub).");

  // For now, send a zeroed response; we'll fill this with Eigen math later.
  response->x_transformed = geometry_msgs::msg::Vector3();
  response->r_rows.clear();
  response->d = geometry_msgs::msg::Vector3();
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LinearAlgebraServerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
