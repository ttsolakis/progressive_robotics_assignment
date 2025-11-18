#pragma once

#include <rclcpp/rclcpp.hpp>
#include <Eigen/Dense>
#include <geometry_msgs/msg/vector3.hpp>

#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>

#include "linear_algebra_service/srv/solve_least_squares.hpp"

class LinearAlgebraServerNode : public rclcpp::Node
{
public:
  explicit LinearAlgebraServerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~LinearAlgebraServerNode();

private:
  using SolveLS = linear_algebra_service::srv::SolveLeastSquares;

  // Service callback
  void handle_request(const std::shared_ptr<SolveLS::Request> request, std::shared_ptr<SolveLS::Response> response);

  // Subscriber callback: called whenever the client publishes x
  void on_solution_msg(const geometry_msgs::msg::Vector3::SharedPtr msg);

  // Worker thread: waits on condition_variable, prints received x
  void worker_loop();

  // --- ROS interfaces ---
  rclcpp::Service<SolveLS>::SharedPtr service_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr solution_sub_;

  // --- Shared state between subscriber and worker thread ---
  std::mutex mutex_;
  std::condition_variable cv_;
  geometry_msgs::msg::Vector3 last_solution_;
  bool has_new_solution_{false};
  std::atomic<bool> running_{true};
  std::thread worker_thread_;
};
