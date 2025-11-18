#include "linear_algebra_client.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>
#include <sstream>
#include <stdexcept>

using SolveLS = linear_algebra_service::srv::SolveLeastSquares;

LinearAlgebraClientNode::LinearAlgebraClientNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("linear_algebra_client", options)
{
  RCLCPP_INFO(this->get_logger(), "LinearAlgebraClientNode started (stub).");

  client_ = this->create_client<SolveLS>("solve_least_squares");

  // Figure out default path to the YAML in this package
  std::string default_path;
  try {
    auto share_dir = ament_index_cpp::get_package_share_directory("linear_algebra_nodes");
    default_path = share_dir + "/config/least_squares_input.yaml";
  } catch (const std::exception & e) {
    RCLCPP_WARN(
      this->get_logger(),
      "Could not get package share directory: %s. Falling back to relative path.",
      e.what());
    default_path = "least_squares_input.yaml";
  }

  // Allow overriding via a parameter
  this->declare_parameter<std::string>("config_file", default_path);
  std::string config_path = this->get_parameter("config_file").as_string();

  RCLCPP_INFO(this->get_logger(), "Loading least-squares input from: %s", config_path.c_str());

  try {
    auto input = load_least_squares_input(config_path);
    A_ = input.A;
    b_ = input.b;
    log_least_squares_input(input);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(this->get_logger(), "Failed to load least-squares input: %s", e.what());
    // In a real system we might handle this more gracefully; for now, just exit.
    throw;
  }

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

  YAML::Node b_node = root["b"];
  if (!b_node || b_node.size() != 3) {
    throw std::runtime_error("Vector b must be a list of 3 numbers");
  }

  for (int j = 0; j < 3; ++j) {
    result.b(j) = b_node[j].as<double>();
  }

  return result;
}

void LinearAlgebraClientNode::log_least_squares_input(const LeastSquaresInput & input)
{
  std::ostringstream oss;
  oss << "Loaded A (" << input.A.rows() << " x " << input.A.cols() << "):\n"
      << input.A << "\n";
  oss << "Loaded b: [ " << input.b.transpose() << " ]";
  RCLCPP_INFO_STREAM(this->get_logger(), oss.str());
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LinearAlgebraClientNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
