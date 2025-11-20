#include "linear_algebra_server.hpp"
#include <sstream>
#include <random>
#include <cmath>
#include <algorithm>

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

// Subscriber: listen to the client's published solution x
  solution_sub_ = this->create_subscription<geometry_msgs::msg::Vector3>(
    "least_squares_solution",
    10,
    std::bind(&LinearAlgebraServerNode::on_solution_msg,
              this,
              std::placeholders::_1));

  // Start worker thread that waits on the condition variable
  worker_thread_ = std::thread(&LinearAlgebraServerNode::worker_loop, this);
}

LinearAlgebraServerNode::~LinearAlgebraServerNode()
{
  // Stop worker loop
  running_ = false;
  cv_.notify_all();
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
}

void LinearAlgebraServerNode::handle_request(const SolveLS::Request::SharedPtr request, SolveLS::Response::SharedPtr response)
{
  // Convert A_rows and b into Eigen types
  const std::size_t M = request->a_rows.size();
  const int n = 3;  // number of columns of A and dimension of x

  // Sanity check: need at least as many rows as columns
  if (M < static_cast<std::size_t>(n)) {
    RCLCPP_ERROR(
      this->get_logger(),
      "Received A with M = %zu < n = %d. Need at least as many rows as columns.",
      M, n);

    return;
  }

  // Sanity check: b size must match A rows
  if (request->b.size() != M) {
    RCLCPP_ERROR(
      this->get_logger(),
      "Received b with size %zu, but A has %zu rows. These must match.",
      request->b.size(), M);
    return;
  }

  // Build A (M x 3)
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(static_cast<Eigen::Index>(M), 3);
  for (std::size_t i = 0; i < M; ++i) {
    const auto & row = request->a_rows[i];
    A(static_cast<Eigen::Index>(i), 0) = row.x;
    A(static_cast<Eigen::Index>(i), 1) = row.y;
    A(static_cast<Eigen::Index>(i), 2) = row.z;
  }

  // Build b (M x 1)
  Eigen::VectorXd b(static_cast<Eigen::Index>(M));
  for (std::size_t i = 0; i < M; ++i) {
    b(static_cast<Eigen::Index>(i)) = request->b[i];
  }

  RCLCPP_INFO(
    this->get_logger(),
    "Received request with A (%zu x 3) and b of size %zu.",
    M, request->b.size());

  // Rank check using SVD
  Eigen::JacobiSVD<Eigen::MatrixXd> svd(A, Eigen::ComputeThinU | Eigen::ComputeThinV);
  const Eigen::VectorXd sing = svd.singularValues();

  const double tol = 1e-7 * std::max(A.rows(), A.cols()) * sing(0);
  int rank = 0;
  for (int i = 0; i < sing.size(); ++i) {
    if (sing(i) > tol) {
      ++rank;
    }
  }

  RCLCPP_INFO(
    this->get_logger(),
    "Rank(A) = %d (n = %d)", rank, n);

  // Compute least-squares solution with Tikhonov regularization if needed
  Eigen::Vector3d x;

  if (rank == n) {
    // -----------------------------------------
    // Full-rank: plain least-squares solution
    // x = arg min ||Ax - b||^2
    // -----------------------------------------
    RCLCPP_INFO(this->get_logger(),
                "A is full rank. Using plain least-squares solution.");
    x = A.colPivHouseholderQr().solve(b);
  } else {
    // -----------------------------------------
    // Rank-deficient: Tikhonov regularization
    //
    //   min ||Ax - b||^2 + delta^2 ||x - c||^2
    //
    // Implemented as augmented LS:
    //   A_reg = [ A   ]  (M+n x n)
    //           [ Δ   ]
    //   b_reg = [ b   ]  (M+n)
    //           [ Δ c ]
    //
    // and solve A_reg x ≈ b_reg with QR.
    // -----------------------------------------
    RCLCPP_WARN(
      this->get_logger(),
      "A is rank-deficient (rank = %d < %d). Using Tikhonov regularization (regression towards zero vector).", rank, n);

    Eigen::Vector3d c;       // Simple ridge regression towards zero vector
    c << 0.0, 0.0, 0.0;

    // Adaptive Tikhonov regularization weights:
    // delta_i = delta_bar * exp(-alpha * sing(i))
    const double delta_bar = 1;  // max regularization weight
    const double alpha     = 10.0;   // controls how fast delta_i decays with sigma_i

    Eigen::Vector3d deltas;
    for (int i = 0; i < n; ++i) {
      double sigma_i = 0.0;
      if (i < sing.size()) {
        sigma_i = sing(i);
      }
      deltas(i) = delta_bar * std::exp(-alpha * sigma_i);
    }

    RCLCPP_INFO(
      this->get_logger(),
      "Adaptive Tikhonov deltas: [%.3e, %.3e, %.3e]",
      deltas(0), deltas(1), deltas(2));

    Eigen::Matrix3d Delta = deltas.asDiagonal();

    // define augmented regularization matrices:
    Eigen::MatrixXd A_reg(A.rows() + n, n);
    Eigen::VectorXd b_reg(b.size() + n);
    // Top part: original system
    A_reg.topRows(A.rows()) = A;
    b_reg.head(b.size())    = b;
    // Bottom part: Δ and Δ c
    A_reg.bottomRows(n) = Delta;
    b_reg.tail(n)       = Delta * c;

    x = A_reg.colPivHouseholderQr().solve(b_reg);
  }

  RCLCPP_INFO(
    this->get_logger(),
        "Computed least-squares solution x = [%.3f, %.3f, %.3f]",
        x.x(), x.y(), x.z());


  // ===== Random rotation R' and displacement d' =====

  // Random engine (thread-local so we don't re-seed on every call)
  static thread_local std::mt19937 rng(std::random_device{}());

  const double two_pi = 2.0 * std::acos(-1.0);
  std::uniform_real_distribution<double> angle_dist(0.0, two_pi);
  std::uniform_real_distribution<double> disp_dist(-1.0, 1.0);

  double yaw   = angle_dist(rng);   // rotation about Z
  double pitch = angle_dist(rng);   // rotation about Y
  double roll  = angle_dist(rng);   // rotation about X

  // R_z(yaw)
  Eigen::Matrix3d Rz;
  Rz << std::cos(yaw), -std::sin(yaw), 0.0,
        std::sin(yaw),  std::cos(yaw), 0.0,
        0.0,            0.0,           1.0;

  // R_y(pitch)
  Eigen::Matrix3d Ry;
  Ry <<  std::cos(pitch), 0.0, std::sin(pitch),
         0.0,             1.0, 0.0,
        -std::sin(pitch), 0.0, std::cos(pitch);

  // R_x(roll)
  Eigen::Matrix3d Rx;
  Rx << 1.0, 0.0,           0.0,
        0.0, std::cos(roll), -std::sin(roll),
        0.0, std::sin(roll),  std::cos(roll);


  // Convention: R = R_z(yaw) * R_y(pitch) * R_x(roll)
  Eigen::Matrix3d R = Rz * Ry * Rx;
  
  // Random displacement d' in [-1, 1]^3
  Eigen::Vector3d d;
  d << disp_dist(rng),
       disp_dist(rng),
       disp_dist(rng);

  // Apply transform: x' = R' * x + d'
  Eigen::Vector3d x_prime = R * x + d;

  RCLCPP_INFO(
    this->get_logger(),
    "Random yaw/pitch/roll = [%.3f, %.3f, %.3f] rad",
    yaw, pitch, roll);

  RCLCPP_INFO(
    this->get_logger(),
    "Random displacement = [%.3f, %.3f, %.3f] m",
    d.x(), d.y(), d.z());

  RCLCPP_INFO(
    this->get_logger(),
    "Transformed solution x' = [%.3f, %.3f, %.3f]",
    x_prime.x(), x_prime.y(), x_prime.z());


  // ----- Fill response -----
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
    "Sent response with x', R' and d'.");
}

// Subscriber callback: store last solution and notify worker thread
void LinearAlgebraServerNode::on_solution_msg(
  const geometry_msgs::msg::Vector3::SharedPtr msg)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    last_solution_ = *msg;
    has_new_solution_ = true;
  }
  cv_.notify_one();
}

// Worker thread: waits on condition variable, prints received x
void LinearAlgebraServerNode::worker_loop()
{
  std::unique_lock<std::mutex> lock(mutex_);
  while (running_) {
    cv_.wait(lock, [this]() {
      return has_new_solution_ || !running_;
    });

    if (!running_) {
      break;
    }

    // Copy data locally
    auto msg = last_solution_;
    has_new_solution_ = false;

    lock.unlock();
    RCLCPP_INFO(
      this->get_logger(),
      "Worker thread: received x from topic 'least_squares_solution': "
      "[%.3f, %.3f, %.3f]",
      msg.x, msg.y, msg.z);
    lock.lock();
  }
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LinearAlgebraServerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
