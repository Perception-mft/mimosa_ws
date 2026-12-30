// Copyright (c) 2025, Autonomous Robots Lab, Norwegian University of Science and Technology
// All rights reserved.

// This source code is licensed under the BSD-style license found in the
// LICENSE file in the root directory of this source tree.

#pragma once

// mimosa
#include "mimosa/imu/manager.hpp"
#include "mimosa/state.hpp"
#include "mimosa/stopwatch.hpp"
#include "mimosa_msgs/msg/graph_manager_debug.hpp"
#include "mimosa_msgs/msg/imu_bias_innovation.hpp"
#include "uas_msgs/msg/mode.hpp"
#include "uas_msgs/msg/mode_enum.hpp"
#include "uas_msgs/msg/connection_status_enum.hpp"
#include "uas_msgs/msg/process_status_enum.hpp"
#include "uas_msgs/msg/sensor_type_enum.hpp"
#include "uas_msgs/msg/system_status.hpp"

// ROS
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>

// GTSAM
#include <gtsam_unstable/nonlinear/IncrementalFixedLagSmoother.h>

#define SMOOTHER_IFL true
namespace mimosa
{
namespace graph
{
struct SmootherConfig
{
  float lag = 0.25;  // s
  float wildfire_threshold = 0.001;
  float relinearize_threshold_translation = 0.1;
  float relinearize_threshold_rotation = 0.1;
  float relinearize_threshold_velocity = 0.1;
  float relinearize_threshold_bias_acc = 0.1;
  float relinearize_threshold_bias_gyro = 0.1;
  float relinearize_threshold_gravity = 0.1;
  int relinearize_skip = 1;
  bool enable_relinearization = true;
  bool evaluate_nonlinear_error = false;
  std::string factorization = "QR";
  bool cache_linearized_factors = true;
  bool enable_detailed_results = false;
  bool enable_partial_relinearization_check = false;
  float initial_position_sigma = 0.1;
  float initial_rotation_yaw_sigma_deg = 1.0;
  float initial_rotation_pitch_roll_sigma_deg = 1.0;
  float initial_velocity_sigma = 0.1;
  float initial_bias_acc_sigma = 0.1;
  float initial_bias_gyro_sigma = 0.1;
  float initial_gravity_sigma = 0.1;
  int additional_update_iterations = 0;
};

void declare_config(SmootherConfig & config);

struct ManagerConfig
{
  std::string map_frame = "map";
  std::string navigation_frame = "navigation";
  std::string body_frame = "body";
  std::string logs_directory = "/tmp/";
  std::string log_level = "info";
  float max_measurement_latency = 0.1;  // s
  float sensor_timeout = 1.0;           // s, no message for this long => sensor DISCONNECTED
  float status_publish_rate = 2.0;      // Hz, rate of the SystemStatus topic
  SmootherConfig smoother;
};

void declare_config(ManagerConfig & config);

class Manager
{
public:
  using Ptr = std::shared_ptr<Manager>;

  enum class DeclarationResult
  {
    FAILURE_CANNOT_INIT_ON_MODALITY = 0,
    FAILURE_ATTITUDE_ESTIMATION,
    FAILURE_OLDER_THAN_INITIALIZATION,
    FAILURE_OLDER_THAN_LAG,
    FAILURE_OLDER_THAN_MAX_LATENCY,
    FAILURE_CANNOT_HANDLE_OUT_OF_ORDER,
    SUCCESS_INITIALIZED,
    SUCCESS_SAME_KEY,
    SUCCESS_OUT_OF_ORDER,
    SUCCESS_NORMAL,
  };

private:
  const ManagerConfig config_;
  std::unique_ptr<spdlog::logger> logger_;
  std::unique_ptr<spdlog::logger> trajectory_logger_;

  // Member variables
  mimosa::imu::Manager::Ptr imu_manager_;
  const gtsam::ISAM2Params isam2_params_;
  bool initialized_ = false;

  State state_;
  gtsam::Key internal_key_;
  // Marginal covariance of the pose in state_, in nav_msgs/Odometry layout. Zero if unavailable.
  std::array<double, 36> pose_covariance_{};

#if SMOOTHER_IFL
  std::unique_ptr<gtsam::IncrementalFixedLagSmoother> smoother_;
#else
  std::unique_ptr<gtsam::ISAM2> smoother_;
#endif
  gtsam::Values optimized_values_;
  std::map<double, gtsam::Key> ts_key_map_;
  std::mutex graph_mutex_;
  mimosa_msgs::msg::GraphManagerDebug debug_msg_;

  // Outputs
  tf2_ros::TransformBroadcaster tf2_broadcaster_;
  tf2_ros::StaticTransformBroadcaster tf2_static_broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odometry_;
  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr pub_transform_stamped_;
  rclcpp::Publisher<mimosa_msgs::msg::GraphManagerDebug>::SharedPtr pub_debug_;
  rclcpp::Publisher<mimosa_msgs::msg::ImuBiasInnovation>::SharedPtr pub_imu_bias_innovation_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_optimized_path_;
  // Latched (transient local) system mode: INITIALIZATION until the graph is initialized, then NAVIGATION
  rclcpp::Publisher<uas_msgs::msg::Mode>::SharedPtr pub_mode_;
  rclcpp::Clock::SharedPtr clock_;

  // System status (see uas_msgs/SystemStatus). Guarded by status_mutex_, separate from graph_mutex_
  // so that sensor callbacks never block on graph optimization.
  struct SensorStatus
  {
    bool received = false;
    rclcpp::Time last_rx{0, 0, RCL_ROS_TIME};  // node clock time of the last message
    double last_stamp = 0.0;                   // header stamp of the last message
  };
  std::mutex status_mutex_;
  SensorStatus sensor_status_[3];  // indexed by uas_msgs::msg::SensorTypeEnum
  uint8_t mode_ = uas_msgs::msg::ModeEnum::INITIALIZATION;
  bool init_finished_ = false;
  builtin_interfaces::msg::Time init_finish_ts_;
  rclcpp::Time last_nav_update_rx_{0, 0, RCL_ROS_TIME};
  uint8_t last_update_source_ = uas_msgs::msg::SensorTypeEnum::IMU;
  double last_update_stamp_ = 0.0;  // stamp of the sensor message behind last_update_source_
  // A graph correction not yet reported in a status message; IMU propagation must not overwrite it.
  bool correction_pending_ = false;
  rclcpp::Publisher<uas_msgs::msg::SystemStatus>::SharedPtr pub_status_;
  rclcpp::TimerBase::SharedPtr status_timer_;

public:
  Manager(rclcpp::Node & pnh, mimosa::imu::Manager::Ptr imu_manager);
  ~Manager();
  // The one step factors are for things that do not require the two step process. Eg. Radar
  DeclarationResult declare(
    const double ts, gtsam::Key & key, const bool use_to_init,
    const gtsam::NonlinearFactorGraph & one_step_factors = {});
  // Status reporting. sensor_type is the manager type: "imu", "lidar" or "radar" (others ignored).
  void reportSensorMessage(const std::string & sensor_type, const double stamp);
  // A measurement from this sensor was successfully added to the graph.
  void reportGraphCorrection(const std::string & sensor_type);
  void getCurrentState(State & state);
  bool getStateUpto(const double ts, State & state);
  void define(
    const gtsam::NonlinearFactorGraph & graph, gtsam::Values & optimized_values,
    const DeclarationResult result);
  inline gtsam::Pose3 getPoseAt(const gtsam::Key key)
  {
    std::lock_guard<std::mutex> lock(graph_mutex_);
    return optimized_values_.at<gtsam::Pose3>(X(key));
  }
  inline gtsam::Values getCurrentOptimizedValues()
  {
    std::lock_guard<std::mutex> lock(graph_mutex_);
    return optimized_values_;
  }
  inline void broadcastMapToBodyTransform(const gtsam::Pose3 & T_W_B, const double ts)
  {
    broadcastTransform(tf2_broadcaster_, T_W_B, config_.map_frame, config_.body_frame, ts);
  }
  inline const gtsam::NonlinearFactorGraph & getFactors() const
  {
#if SMOOTHER_IFL
    return smoother_->getFactors();
#else
    return smoother_->getFactorsUnsafe();
#endif
  }

private:
  gtsam::ISAM2Params getISAM2Params() const;
  void initializeGraph(
    const double ts, const gtsam::Key key, const gtsam::Pose3 & T_W_B, const V3D & vel,
    const gtsam::imuBias::ConstantBias & bias,
    const gtsam::NonlinearFactorGraph & additional_factors = {});
  bool getStateUptoNoLock(const double ts, State & state);
  void rekeyOneStepFactors(
    const gtsam::NonlinearFactorGraph & one_step_factors, const gtsam::Key new_key,
    gtsam::NonlinearFactorGraph & rekeyed_one_step_factors);
  DeclarationResult declareNoLock(
    const double ts, gtsam::Key & key, const bool use_to_init,
    const gtsam::NonlinearFactorGraph & one_step_factors);
  void handleImuMeasurement(const double ts);
  void handleImuPropagation(
    const double ts, const gtsam::NavState & nav_state, const State & propagation_base_state);
  void defineNoLock(
    const gtsam::NonlinearFactorGraph & graph, gtsam::Values & optimized_values,
    const DeclarationResult result);
  std::vector<double> getSmootherTimestampsNoLock();
  void updateStateToKeyTs(const gtsam::Key key, const double ts);
  void updatePoseCovariance(const gtsam::Key key, const gtsam::Pose3 & pose);
  void publishStateEstimate(const gtsam::NavState & nav_state, const double ts);
  void publishResults();
  // Publishes how much the bias of state_ changed from the bias predicted before the update.
  void publishImuBiasInnovation(const gtsam::imuBias::ConstantBias & predicted_bias);
  void publishMode(const uint8_t mode);
  void publishStatus();
  inline gtsam::Key getNextKey() { return internal_key_++; }
  inline void discardCurrentKey() { internal_key_--; }
  inline void resetKey() { internal_key_ = 1; }
};

}  // namespace graph
}  // namespace mimosa
