#include "linear_algebra_server.hpp"
#include <sstream>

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

void LinearAlgebraServerNode::handle_request(const SolveLS::Request::SharedPtr request, SolveLS::Response::SharedPtr response)
{
  // Convert A_rows and b into Eigen types
  const std::size_t M = request->a_rows.size();

  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(static_cast<Eigen::Index>(M), 3);
  for (std::size_t i = 0; i < M; ++i) {
    const auto & row = request->a_rows[i];
    A(static_cast<Eigen::Index>(i), 0) = row.x;
    A(static_cast<Eigen::Index>(i), 1) = row.y;
    A(static_cast<Eigen::Index>(i), 2) = row.z;
  }

  Eigen::Vector3d b;
  b << request->b.x, request->b.y, request->b.z;

  RCLCPP_INFO(
    this->get_logger(),
    "Received request with A (%zu x 3) and b = [%.3f, %.3f, %.3f]",
    M, b.x(), b.y(), b.z());

  // ------------------------------------------------------------------
  // TODO: IMPLEMENT CORE MATH HERE
  //

  // Placeholder: x' = [0, 0, 0], R' = I, d' = [0, 0, 0]
  Eigen::Vector3d x_prime = Eigen::Vector3d::Zero();
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d d = Eigen::Vector3d::Zero();

  // x_transformed
  response->x_transformed.x = x_prime.x();
  response->x_transformed.y = x_prime.y();
  response->x_transformed.z = x_prime.z();

  // R' rows
  response->r_rows.resize(3);
  for (int i = 0; i < 3; ++i) {
    geometry_msgs::msg::Vector3 row;
    row.x = R(i, 0);
    row.y = R(i, 1);
    row.z = R(i, 2);
    response->r_rows[i] = row;
  }

  // d'
  response->d.x = d.x();
  response->d.y = d.y();
  response->d.z = d.z();

  RCLCPP_INFO(
    this->get_logger(),
    "Sent placeholder response x' = [%.3f, %.3f, %.3f].",
    x_prime.x(), x_prime.y(), x_prime.z());
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LinearAlgebraServerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
