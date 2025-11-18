#pragma once

#include <string>
#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include "linear_algebra_service/srv/solve_least_squares.hpp"


class LinearAlgebraClientNode : public rclcpp::Node
{
public:
  explicit LinearAlgebraClientNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  private:
    using SolveLS = linear_algebra_service::srv::SolveLeastSquares;

    struct LeastSquaresInput
    {
        Eigen::MatrixXd A;    // M x 3
        Eigen::Vector3d b;    // 3 x 1
    };

  LeastSquaresInput load_least_squares_input(const std::string & path);
  void log_least_squares_input(const LeastSquaresInput & input);

  rclcpp::Client<SolveLS>::SharedPtr client_;

  // Stored data from YAML
  Eigen::MatrixXd A_;
  Eigen::Vector3d b_;
};
