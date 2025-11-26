#include <memory>
#include <string>
#include <vector>
#include <chrono>
#include <random>
#include <cmath>
#include <sstream>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <rviz_visual_tools/rviz_visual_tools.hpp>

#include <Eigen/Geometry>

// --- Bonus 2: trajectory message types ---
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <builtin_interfaces/msg/duration.hpp>

using namespace std::chrono_literals;

class Ur20DisplayNode : public rclcpp::Node
{
public:
  explicit Ur20DisplayNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp::Node("ur20_display", options),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    RCLCPP_INFO(this->get_logger(), "Starting Ur20DisplayNode");

    // Declare & get joint configuration from parameters
    // UR arms have 6 joints: shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3
    std::vector<double> default_joints = {0.0, -1.57, 1.57, 0.0, 0.0, 0.0};
    this->declare_parameter<std::vector<double>>("joint_positions", default_joints);

    if (!this->get_parameter("joint_positions", joint_positions_)) {
      RCLCPP_WARN(
        this->get_logger(),
        "Parameter 'joint_positions' not set, using default configuration.");
      joint_positions_ = default_joints;
    }

    if (joint_positions_.size() != 6) {
      RCLCPP_WARN(
        this->get_logger(),
        "Expected 6 joint positions for UR20, got %zu. "
        "Truncating or padding with zeros as needed.",
        joint_positions_.size());
      joint_positions_.resize(6, 0.0);
    }

    // --- Bonus 1: create random goal joint configuration ---
    const std::size_t n_joints = joint_positions_.size();
    goal_positions_.resize(n_joints);

    // Random offsets in [-pi/4, pi/4] around the initial configuration
    std::mt19937 rng(std::random_device{}());
    const double pi = 3.14159265358979323846;
    std::uniform_real_distribution<double> dist(-pi / 4.0, pi / 4.0);

    for (std::size_t i = 0; i < n_joints; ++i) {
      goal_positions_[i] = joint_positions_[i] + dist(rng);
    }

    RCLCPP_INFO(this->get_logger(), "Created random goal joint configuration:");
    {
      std::ostringstream oss;
      oss << "q0 = [ ";
      for (double q : joint_positions_) {
        oss << q << " ";
      }
      oss << "], q_goal = [ ";
      for (double qg : goal_positions_) {
        oss << qg << " ";
      }
      oss << "]";
      RCLCPP_INFO_STREAM(this->get_logger(), oss.str());
    }

    // Compute total steps for 1.5 periods
    steps_total_ = static_cast<std::size_t>((periods_total_ * T_period_) / dt_seconds_);
    trajectory_initialized_ = true;

    // --- Bonus 2: precompute full joint-space trajectory and create publisher ---
    traj_pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "ur20_trajectory",
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());

    traj_msg_.header.frame_id = "world";
    traj_msg_.joint_names = {
      "shoulder_pan_joint",
      "shoulder_lift_joint",
      "elbow_joint",
      "wrist_1_joint",
      "wrist_2_joint",
      "wrist_3_joint"
    };

    traj_msg_.points.resize(steps_total_);

    for (std::size_t k = 0; k < steps_total_; ++k) {
      double t = static_cast<double>(k) * dt_seconds_;
      const double pi_local = 3.14159265358979323846;
      double phase = 2.0 * pi_local * t / T_period_;  // same period as in publish_joint_state()

      trajectory_msgs::msg::JointTrajectoryPoint point;
      point.positions.resize(n_joints);

      for (std::size_t i = 0; i < n_joints; ++i) {
        double q0  = joint_positions_[i];
        double qg  = goal_positions_[i];
        double mid = 0.5 * (q0 + qg);
        double amp = 0.5 * (qg - q0);
        point.positions[i] = mid + amp * std::sin(phase);
      }

      // time_from_start in seconds → builtin_interfaces/Duration
      builtin_interfaces::msg::Duration dur;
      dur.sec = static_cast<int32_t>(t);
      dur.nanosec = static_cast<uint32_t>((t - static_cast<double>(dur.sec)) * 1e9);
      point.time_from_start = dur;

      traj_msg_.points[k] = point;
    }

    traj_msg_ready_ = true;
    RCLCPP_INFO(
      this->get_logger(),
      "Precomputed UR20 joint trajectory with %zu points.", steps_total_);

    // Publisher for joint states
    joint_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
      "joint_states", rclcpp::QoS(10));

    // Periodic timer: publish joint states and do TF checks
    timer_ = this->create_wall_timer(
      std::chrono::duration<double>(dt_seconds_),
      std::bind(&Ur20DisplayNode::timer_callback, this));
  }

  // Must be called after the node is wrapped in a shared_ptr (in main)
  void init_visual_tools()
  {
    // Now it is safe to use shared_from_this()
    auto node_ptr = shared_from_this();

    visual_tools_ = std::make_shared<rviz_visual_tools::RvizVisualTools>(
      "world",              // base frame for markers
      "ur20_visual_tools",  // marker topic
      node_ptr);

    visual_tools_->loadMarkerPub();
    visual_tools_->deleteAllMarkers();
    visual_tools_->enableBatchPublishing();

    RCLCPP_INFO(this->get_logger(), "RvizVisualTools initialized.");
  }

private:
  void timer_callback()
  {
    // --- Bonus 2: publish the full trajectory once at the start ---
    if (traj_msg_ready_ && !traj_msg_published_) {
      traj_msg_.header.stamp = this->now();
      traj_pub_->publish(traj_msg_);
      traj_msg_published_ = true;
      RCLCPP_INFO(
        this->get_logger(),
        "Published UR20 joint trajectory on topic 'ur20_trajectory'.");
    }

    publish_joint_state();
    update_and_visualize_tf();
  }

  void publish_joint_state()
  {
    auto msg = sensor_msgs::msg::JointState();
    msg.header.stamp = this->now();

    // UR description uses these joint names for all URX / URXe arms:
    msg.name = {
      "shoulder_pan_joint",
      "shoulder_lift_joint",
      "elbow_joint",
      "wrist_1_joint",
      "wrist_2_joint",
      "wrist_3_joint"
    };

    const std::size_t n_joints = joint_positions_.size();
    msg.position.resize(n_joints);

    // --- Bonus 1: periodic trajectory for 1.5 periods ---
    if (trajectory_initialized_ && !trajectory_finished_) {
      // Current time along the trajectory
      double t = step_idx_ * dt_seconds_;
      const double pi = 3.14159265358979323846;
      double phase = 2.0 * pi * t / T_period_;  // sinusoid with period T_period_

      for (std::size_t i = 0; i < n_joints; ++i) {
        double q0  = joint_positions_[i];
        double qg  = goal_positions_[i];
        double mid = 0.5 * (q0 + qg);
        double amp = 0.5 * (qg - q0);

        // Periodic trajectory between q0 and qg:
        // q_i(t) = mid + amp * sin(phase)
        msg.position[i] = mid + amp * std::sin(phase);
      }

      ++step_idx_;
      if (step_idx_ >= steps_total_) {
        trajectory_finished_ = true;
        RCLCPP_INFO(this->get_logger(),
                    "Completed %.1f periods of the trajectory.", periods_total_);
      }

    } else if (trajectory_initialized_ && trajectory_finished_) {
      // After 1.5 periods, hold the goal configuration
      for (std::size_t i = 0; i < n_joints; ++i) {
        msg.position[i] = goal_positions_[i];
      }

    } else {
      // Fallback: static initial configuration
      msg.position = joint_positions_;
    }

    joint_pub_->publish(msg);
  }

  void update_and_visualize_tf()
  {
    // TF frames:
    // - elbow link: "forearm_link" (from UR description)
    // - gripper link: "gripper_link" (we added it)
    // - world frame: "world" (we'll define world->base_link in the launch file)
    const std::string world_frame   = "world";
    const std::string elbow_frame   = "forearm_link";
    const std::string gripper_frame = "gripper_link";

    geometry_msgs::msg::TransformStamped tf_elbow_gripper;
    geometry_msgs::msg::TransformStamped tf_world_elbow;
    geometry_msgs::msg::TransformStamped tf_world_gripper;

    try {
      tf_elbow_gripper = tf_buffer_.lookupTransform(
        elbow_frame, gripper_frame, tf2::TimePointZero);
      tf_world_elbow = tf_buffer_.lookupTransform(
        world_frame, elbow_frame, tf2::TimePointZero);
      tf_world_gripper = tf_buffer_.lookupTransform(
        world_frame, gripper_frame, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "TF lookup failed: %s", ex.what());
      return;
    }

    // Convert to Eigen::Isometry3d
    Eigen::Isometry3d T_elbow_gripper = tf2::transformToEigen(tf_elbow_gripper);
    Eigen::Isometry3d T_world_elbow   = tf2::transformToEigen(tf_world_elbow);
    Eigen::Isometry3d T_world_gripper = tf2::transformToEigen(tf_world_gripper);

    // Check that: Tf_world_elbow * Tf_elbow_gripper ≈ Tf_world_gripper
    Eigen::Isometry3d T_world_gripper_expected = T_world_elbow * T_elbow_gripper;
    Eigen::Isometry3d T_error =
      T_world_gripper_expected.inverse() * T_world_gripper;

    double trans_error = T_error.translation().norm();
    Eigen::AngleAxisd aa(T_error.rotation());
    double rot_error = std::fabs(aa.angle());

    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "TF check: |Δp| = %.6f m, |Δθ| = %.6f rad",
      trans_error, rot_error);

    // Visualize Tf_world_gripper as an XYZ-oriented frame in RViz
    if (visual_tools_) {
      visual_tools_->publishAxisLabeled(
        T_world_gripper,
        "Tf_elbow_gripper");
      visual_tools_->trigger();
    }
  }

  // --- ROS interfaces ---
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

    // --- Bonus 2: trajectory publisher + message ---
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr traj_pub_;
  trajectory_msgs::msg::JointTrajectory traj_msg_;
  bool traj_msg_ready_     = false;
  bool traj_msg_published_ = false;


  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  std::shared_ptr<rviz_visual_tools::RvizVisualTools> visual_tools_;

  // Joint configuration from parameters
  std::vector<double> joint_positions_;

  // --- Bonus 1: trajectory-related members ---
  std::vector<double> goal_positions_;    // random goal configuration

  bool trajectory_initialized_ = false;
  bool trajectory_finished_    = false;

  double T_period_      = 4.0;    // seconds per period
  double periods_total_ = 1.5;    // total periods to generate
  double dt_seconds_    = 0.05;   // timer period = 50 ms

  std::size_t step_idx_    = 0;
  std::size_t steps_total_ = 0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<Ur20DisplayNode>();

  // IMPORTANT: only now is it safe to call shared_from_this() inside the node,
  // so we initialize RViz Visual Tools in a separate step.
  node->init_visual_tools();

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
