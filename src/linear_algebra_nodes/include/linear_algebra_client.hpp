#pragma once

#include <string>
#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/vector3.hpp>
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
        Eigen::VectorXd b;    // M x 1
    };

  LeastSquaresInput load_least_squares_input(const std::string & path);
  void log_least_squares_input(const LeastSquaresInput & input);

  // Send request (called once via timer)
  void send_request_once();

  rclcpp::Client<SolveLS>::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr solution_pub_;

  // Stored data from YAML
  Eigen::MatrixXd A_;
  Eigen::VectorXd b_;

  bool request_sent_{false};
};
