#pragma once

#include <rclcpp/rclcpp.hpp>
#include "linear_algebra_service/srv/solve_least_squares.hpp"

class LinearAlgebraClientNode : public rclcpp::Node
{
public:
  explicit LinearAlgebraClientNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  rclcpp::Client<linear_algebra_service::srv::SolveLeastSquares>::SharedPtr client_;
};
