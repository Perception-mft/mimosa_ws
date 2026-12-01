// Copyright (c) 2025, Autonomous Robots Lab, Norwegian University of Science and Technology
// All rights reserved.

// This source code is licensed under the BSD-style license found in the
// LICENSE file in the root directory of this source tree.

#pragma once

// mimosa
#include "mimosa_msgs/msg/radar_manager_debug.hpp"
#include "radar_msgs/msg/radar_scan.hpp"

#include "mimosa/radar/factor.hpp"
#include "mimosa/radar/utils.hpp"
#include "mimosa/sensor_manager_base.hpp"

namespace mimosa
{
namespace radar
{
struct ManagerConfig
{
  SensorManagerBaseConfig base;

  // Radar-specific fields
  // Input message type: "auto" (detect from the publisher on the input topic),
  // "pointcloud2" (sensor_msgs/PointCloud2) or "radar_scan" (radar_msgs/RadarScan)
  std::string msg_type = "auto";
  // Max time to wait for the IMU buffer to cover the radar frame before dropping the frame
  float imu_wait_timeout_s = 1.0;
  float auto_detect_period_s = 0.5;
  // RadarScan only: true if azimuth is positive clockwise (to the right), e.g. AWSIM, which
  // comes from Unity's left-handed frame. REP-103 / radar_msgs expect anticlockwise positive.
  bool azimuth_clockwise = false;
  // RadarScan only: true if elevation is positive downward; flips it back to REP-103 (up positive).
  bool invert_elevation = false;
  bool is_exposure_compensated = true;
  float range_min = 0.1;
  float range_max = 20.0;
  float threshold_azimuth_deg = 60.0;
  float threshold_elevation_deg = 60.0;
  float filter_min_db = 5;
  float frame_ms = 18.5;
  float noise_sigma = 0.1;
};

void declare_config(ManagerConfig & config);

class Manager : public SensorManagerBase<ManagerConfig, sensor_msgs::msg::PointCloud2>
{
private:
  // Member variables
  TargetVector valid_targets_;
  rclcpp::Subscription<radar_msgs::msg::RadarScan>::SharedPtr sub_scan_;
  rclcpp::TimerBase::SharedPtr detect_timer_;
  mimosa_msgs::msg::RadarManagerDebug debug_msg_;

  // Outputs
  rclcpp::Publisher<mimosa_msgs::msg::RadarManagerDebug>::SharedPtr pub_debug_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_filtered_points_;

public:
  Manager(
    rclcpp::Node & pnh, mimosa::imu::Manager::Ptr imu_manager,
    mimosa::graph::Manager::Ptr graph_manager);
  void callback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) override;
  void callbackScan(radar_msgs::msg::RadarScan::ConstSharedPtr msg);

  // Shadows the base implementation so that the RadarScan subscription is also reported
  inline std::string getSubscribedTopic() const
  {
    if (sub_scan_) {
      return sub_scan_->get_topic_name();
    }
    return SensorManagerBase::getSubscribedTopic();
  }

private:
  void subscribeScanIfEnabled(rclcpp::Node & node);
  // Waits for a publisher on the input topic and subscribes using its message type
  void startAutoDetect(rclcpp::Node & node);
  bool tryAutoDetect(rclcpp::Node & node, const std::string & topic);
  // Steps shared by both message types after the common validations have passed
  void setCorrectedTimestamp();
  void process(Stopwatch & sw);
  template <typename PointT>
  void convert(
    sensor_msgs::msg::PointCloud2::ConstSharedPtr msg, pcl::PointCloud<mmWavePoint> & points);
  void convert(
    radar_msgs::msg::RadarScan::ConstSharedPtr msg, pcl::PointCloud<mmWavePoint> & points);
  void preprocess(const pcl::PointCloud<mmWavePoint> & points);
  void getFactors(gtsam::NonlinearFactorGraph & new_factors);
};
}  // namespace radar
}  // namespace mimosa
