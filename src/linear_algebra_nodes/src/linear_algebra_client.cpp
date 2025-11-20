#include "linear_algebra_client.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>
#include <geometry_msgs/msg/vector3.hpp>
#include <sstream>
#include <stdexcept>
#include <chrono>

using SolveLS = linear_algebra_service::srv::SolveLeastSquares;
using namespace std::chrono_literals;

LinearAlgebraClientNode::LinearAlgebraClientNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("linear_algebra_client", options)
{
  RCLCPP_INFO(this->get_logger(), "LinearAlgebraClientNode started (stub).");

  client_ = this->create_client<SolveLS>("solve_least_squares");

  solution_pub_ = this->create_publisher<geometry_msgs::msg::Vector3>(
    "least_squares_solution", 10);

  // Figure out default path to the YAML in this package
  std::string default_path = "/ros2_ws/src/linear_algebra_nodes/config/least_squares_input.yaml";

  try {
    auto share_dir = ament_index_cpp::get_package_share_directory("linear_algebra_nodes");
    RCLCPP_INFO(
      this->get_logger(),
      "Package share directory is: %s (default YAML: %s)",
      share_dir.c_str(), default_path.c_str());
  } catch (const std::exception & e) {
    RCLCPP_WARN(
      this->get_logger(),
      "Could not get package share directory: %s. Using src path: %s",
      e.what(), default_path.c_str());
  }

  // Declare a 'config_file' parameter with this default
  std::string config_file;
  this->declare_parameter<std::string>("config_file", default_path);
  this->get_parameter("config_file", config_file);

  RCLCPP_INFO(this->get_logger(), "Loading least-squares input from: %s", config_file.c_str());

  try {
    auto input = load_least_squares_input(config_file);
    A_ = input.A;
    b_ = input.b;
    log_least_squares_input(input);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(this->get_logger(), "Failed to load least-squares input: %s", e.what());
    // In a real system we might handle this more gracefully; for now, just exit.
    throw;
  }

  // Timer: once spinning, try to send the request
  timer_ = this->create_wall_timer(
    500ms,
    std::bind(&LinearAlgebraClientNode::send_request_once, this));

}

LinearAlgebraClientNode::LeastSquaresInput
LinearAlgebraClientNode::load_least_squares_input(const std::string & path)
{
  LeastSquaresInput result;

  YAML::Node root = YAML::LoadFile(path);
  if (!root["A"]) {
    throw std::runtime_error("YAML file is missing key 'A'");
  }
  if (!root["b"]) {
    throw std::runtime_error("YAML file is missing key 'b'");
  }

  // ---- A: M x 3 ----
  YAML::Node A_node = root["A"];
  const std::size_t M = A_node.size();
  if (M < 3) {
    throw std::runtime_error("Matrix A must have at least 3 rows (M >= 3)");
  }

  result.A.resize(static_cast<Eigen::Index>(M), 3);

  for (std::size_t i = 0; i < M; ++i) {
    YAML::Node row = A_node[i];
    if (!row || row.size() != 3) {
      throw std::runtime_error("Each row of A must be a list of 3 numbers");
    }
    for (std::size_t j = 0; j < 3; ++j) {
      result.A(static_cast<Eigen::Index>(i), static_cast<Eigen::Index>(j)) =
        row[j].as<double>();
    }
  }

  // ---- b: M x 1 ----
  YAML::Node b_node = root["b"];
  if (!b_node || !b_node.IsSequence()) {
    throw std::runtime_error("Vector b must be a sequence (YAML list)");
  }

  if (b_node.size() != M) {
    throw std::runtime_error("Vector b must have size M to match the number of rows of A");
  }

  result.b.resize(static_cast<Eigen::Index>(M));
  for (std::size_t i = 0; i < M; ++i) {
    result.b(static_cast<Eigen::Index>(i)) = b_node[i].as<double>();
  }

  return result;
}

void LinearAlgebraClientNode::log_least_squares_input(const LeastSquaresInput & input)
{
  std::ostringstream oss;
  oss << "Loaded A (" << input.A.rows() << " x " << input.A.cols() << "):\n"
      << input.A << "\n";
  oss << "Loaded b (size " << input.b.size() << "): [ "
      << input.b.transpose() << " ]";
  RCLCPP_INFO_STREAM(this->get_logger(), oss.str());
}

void LinearAlgebraClientNode::send_request_once()
{
  if (request_sent_) {
    return;  // only send one request
  }

  if (!client_->wait_for_service(0s)) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Service 'solve_least_squares' not available yet...");
    return;
  }

  auto request = std::make_shared<SolveLS::Request>();

  // Fill A_rows from A_ (M x 3)
  const auto M = static_cast<std::size_t>(A_.rows());
  request->a_rows.resize(M);
  for (std::size_t i = 0; i < M; ++i) {
    geometry_msgs::msg::Vector3 row;
    row.x = A_(static_cast<Eigen::Index>(i), 0);
    row.y = A_(static_cast<Eigen::Index>(i), 1);
    row.z = A_(static_cast<Eigen::Index>(i), 2);
    request->a_rows[i] = row;
  }

  // Fill b (M x 1) into float64[]
  const auto Mb = static_cast<std::size_t>(b_.size());
  request->b.resize(Mb);
  for (std::size_t i = 0; i < Mb; ++i) {
    request->b[i] = b_(static_cast<Eigen::Index>(i));
  }

  RCLCPP_INFO(
    this->get_logger(),
    "Sending SolveLeastSquares request with A (%ld x 3) and b size %ld.",
    A_.rows(), b_.size());

  auto response_callback =
    [this](rclcpp::Client<SolveLS>::SharedFuture future_response)
    {
      auto resp = future_response.get();
      const auto & x_prime_msg = resp->x_transformed;

      RCLCPP_INFO(
        this->get_logger(),
        "Received response from server: x' = [%.3f, %.3f, %.3f]",
        x_prime_msg.x, x_prime_msg.y, x_prime_msg.z);

      // ---- Rebuild R' ----
      if (resp->r_rows.size() != 3) {
        RCLCPP_ERROR(
          this->get_logger(),
          "Response r_rows has size %zu, expected 3.",
          resp->r_rows.size());
        return;
      }

      Eigen::Matrix3d R;
      for (int i = 0; i < 3; ++i) {
        R(i, 0) = resp->r_rows[i].x;
        R(i, 1) = resp->r_rows[i].y;
        R(i, 2) = resp->r_rows[i].z;
      }

      // ---- Rebuild d' and x' ----
      Eigen::Vector3d d(resp->d.x, resp->d.y, resp->d.z);
      Eigen::Vector3d x_prime(x_prime_msg.x, x_prime_msg.y, x_prime_msg.z);

      // Inverse transform: x = R'^T (x' - d')
      Eigen::Vector3d x = R.transpose() * (x_prime - d);

      RCLCPP_INFO(
        this->get_logger(),
        "Recovered x = [%.3f, %.3f, %.3f]",
        x.x(), x.y(), x.z());

      // Publish x
      geometry_msgs::msg::Vector3 x_msg;
      x_msg.x = x.x();
      x_msg.y = x.y();
      x_msg.z = x.z();
      solution_pub_->publish(x_msg);

      RCLCPP_INFO(
        this->get_logger(),
        "Published x to topic 'least_squares_solution'.");

    };

  (void)client_->async_send_request(request, response_callback);
  request_sent_ = true;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LinearAlgebraClientNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
