#pragma once

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include "linear_algebra_service/srv/solve_least_squares.hpp"

class LinearAlgebraServerNode : public rclcpp::Node
{
public:
  explicit LinearAlgebraServerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  using SolveLS = linear_algebra_service::srv::SolveLeastSquares;

  rclcpp::Service<SolveLS>::SharedPtr service_;

  void handle_request(
    const std::shared_ptr<SolveLS::Request> request,
    std::shared_ptr<SolveLS::Response> response);
};
