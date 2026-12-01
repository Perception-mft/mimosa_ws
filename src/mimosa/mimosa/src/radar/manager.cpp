// Copyright (c) 2025, Autonomous Robots Lab, Norwegian University of Science and Technology
// All rights reserved.

// This source code is licensed under the BSD-style license found in the
// LICENSE file in the root directory of this source tree.

#include "mimosa/radar/manager.hpp"

#include <fmt/ranges.h>

namespace mimosa
{
namespace radar
{
Manager::Manager(
  rclcpp::Node & pnh, mimosa::imu::Manager::Ptr imu_manager,
  mimosa::graph::Manager::Ptr graph_manager)
: SensorManagerBase<ManagerConfig, sensor_msgs::msg::PointCloud2>(
    pnh, config::checkValid(config::fromRos<ManagerConfig>(pnh)), imu_manager, graph_manager, "radar")
{
  pub_debug_ = pnh.create_publisher<mimosa_msgs::msg::RadarManagerDebug>("radar/manager/debug", 1);
  pub_filtered_points_ =
    pnh.create_publisher<sensor_msgs::msg::PointCloud2>("radar/manager/filtered_points", 1);

  if (config_.msg_type == "radar_scan") {
    subscribeScanIfEnabled(pnh);
  } else if (config_.msg_type == "pointcloud2") {
    subscribeIfEnabled(pnh);
  } else {
    startAutoDetect(pnh);
  }
}

void Manager::startAutoDetect(rclcpp::Node & node)
{
  if (!isEnabled()) {
    return;
  }
  // Resolve the internal topic name so that launch-file remappings are taken into account
  const std::string topic = node.get_node_topics_interface()->resolve_topic_name(
    manager_type_ + "/manager/" + manager_type_ + "_in");
  if (tryAutoDetect(node, topic)) {
    return;
  }
  logger_->info("Waiting for a publisher on {} to detect the radar message type", topic);
  detect_timer_ = node.create_wall_timer(
    std::chrono::duration<double>(config_.auto_detect_period_s), [this, &node, topic]() {
      if (tryAutoDetect(node, topic)) {
        detect_timer_->cancel();
      }
    },
    callback_group_);
}

bool Manager::tryAutoDetect(rclcpp::Node & node, const std::string & topic)
{
  static const std::string kPointCloud2 = "sensor_msgs/msg/PointCloud2";
  static const std::string kRadarScan = "radar_msgs/msg/RadarScan";

  const auto topics = node.get_topic_names_and_types();
  const auto it = topics.find(topic);
  if (it == topics.end()) {
    return false;
  }
  for (const auto & type : it->second) {
    if (type == kPointCloud2) {
      logger_->info("Detected {} on {}", type, topic);
      subscribeIfEnabled(node);
      return true;
    }
    if (type == kRadarScan) {
      logger_->info("Detected {} on {}", type, topic);
      subscribeScanIfEnabled(node);
      return true;
    }
  }
  logger_->error(
    "Topic {} has unsupported type(s) [{}]. Expected {} or {}", topic,
    fmt::join(it->second, ", "), kPointCloud2, kRadarScan);
  return false;
}

void Manager::subscribeScanIfEnabled(rclcpp::Node & node)
{
  if (!isEnabled()) {
    return;
  }
  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;
  auto qos = rclcpp::SensorDataQoS();
  if (config_.base.reliable_qos) {
    qos.reliable();
  }
  sub_scan_ = node.create_subscription<radar_msgs::msg::RadarScan>(
    manager_type_ + "/manager/" + manager_type_ + "_in", qos,
    [this](const radar_msgs::msg::RadarScan::ConstSharedPtr msg) { callbackScan(msg); }, options);
}

void Manager::callback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  Stopwatch sw;
  if (!passesCommonValidations(msg)) {
    return;
  }
  setCorrectedTimestamp();

  Stopwatch sw_preprocess;
  pcl::PointCloud<mmWavePoint> points;
  static const PType point_type = decodePointType(msg->fields);
  switch (point_type) {
    case PType::Rio:
      convert<rioPoint>(msg, points);
      break;
    case PType::mmWave:
      convert<mmWavePoint>(msg, points);
      break;
    default:
      throw std::runtime_error("Unsupported point type");
  }
  preprocess(points);
  debug_msg_.t_preprocess = sw_preprocess.elapsedMs();

  process(sw);
}

void Manager::callbackScan(const radar_msgs::msg::RadarScan::ConstSharedPtr msg)
{
  Stopwatch sw;
  if (!passesCommonValidations<radar_msgs::msg::RadarScan>(msg)) {
    return;
  }
  if (msg->returns.empty()) {
    logger_->warn("Received RadarScan with no returns. Ignoring this measurement");
    return;
  }
  setCorrectedTimestamp();

  Stopwatch sw_preprocess;
  pcl::PointCloud<mmWavePoint> points;
  convert(msg, points);
  preprocess(points);
  debug_msg_.t_preprocess = sw_preprocess.elapsedMs();

  process(sw);
}

void Manager::setCorrectedTimestamp()
{
  // The timestamp should always be in the center of the exposure. If it is not, then this should be compensated for.
  corrected_ts_ = header_ts_ + (config_.is_exposure_compensated ? 0 : config_.frame_ms * 1e-3 / 2);
  logger_->debug("Header timestamp: {}, Corrected timestamp: {}", header_ts_, corrected_ts_);

  static bool first = true;
  if (first) {
    first = false;
    broadcastStaticTransform(corrected_ts_);
  }
}

void Manager::process(Stopwatch & sw)
{
  logger_->trace("Getting angular velocity");
  V3D angular_velocity_mean = V3D::Zero();
  ImuBuffer imu_measurements;
  const double ts_imu_end = corrected_ts_ + config_.frame_ms * 1e-3 / 2;
  // Radar runs in its own callback group, so it can get ahead of the IMU buffer whenever the IMU
  // callback is waiting on the graph mutex during a smoother update. Wait for the IMU to catch up.
  if (!imu_manager_->waitForMeasurementsUpTo(ts_imu_end, config_.imu_wait_timeout_s)) {
    logger_->warn(
      "IMU buffer did not reach radar frame end ts {} within {} s. Skipping radar frame.",
      ts_imu_end, config_.imu_wait_timeout_s);
    return;
  }
  try {
    imu_manager_->getInterpolatedMeasurements(
      corrected_ts_ - config_.frame_ms * 1e-3 / 2, corrected_ts_ + config_.frame_ms * 1e-3 / 2,
      imu_measurements);
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    logger_->error(
      "Failed to get interpolated IMU measurements for angular velocity calculation. "
      "Skipping pointcloud processing.");
    return;
  }

  size_t number_of_measurements = 0;
  for (auto it = imu_measurements.begin(); it != imu_measurements.end(); ++it) {
    angular_velocity_mean += it->second.tail<3>();
    number_of_measurements++;
  }
  angular_velocity_mean /= (double)number_of_measurements;
  logger_->trace("Angular velocity: {}", streamToString(angular_velocity_mean.transpose()));

  if (valid_targets_.size() < 3) {
    logger_->warn("Few valid targets after filtering: {}", valid_targets_.size());
  }
  debug_msg_.n_points_valid = valid_targets_.size();

  gtsam::NonlinearFactorGraph new_factors;
  auto dhf = std::make_shared<DopplerHessianFactor>(
    valid_targets_, config_.base.T_B_S, angular_velocity_mean, X(0), V(0), B(0),
    config_.noise_sigma);
  new_factors.add(dhf);

  logger_->debug("Declaring (ts: {})", corrected_ts_);
  Stopwatch sw_declare;
  graph::Manager::DeclarationResult dr =
    graph_manager_->declare(corrected_ts_, new_key_, config_.base.use_to_init, new_factors);

  if (!handleDeclarationResult(dr)) {
    return;
  }
  initialized_ = true;
  debug_msg_.t_graph_declare = sw_declare.elapsedMs();

  // currently not updating static vs dynamic points
  // debug_msg_.n_points_static = dhf->getStatic().size();
  // debug_msg_.n_points_dynamic = dhf->getDynamic().size();
  debug_msg_.header.stamp = toStamp(corrected_ts_);
  debug_msg_.t_full = sw.elapsedMs();
  logger_->debug(
    "Finished processing radar measurement in {} ms. Was assigned key: {}", debug_msg_.t_full,
    gdkf(new_key_));
  pub_debug_->publish(debug_msg_);
}

template <typename PointT>
void Manager::convert(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg, pcl::PointCloud<mmWavePoint> & points)
{
  if constexpr (std::is_same<PointT, mmWavePoint>::value) {
    pcl::fromROSMsg(*msg, points);
  } else if constexpr (std::is_same<PointT, rioPoint>::value) {
    pcl::PointCloud<rioPoint> temp;
    pcl::fromROSMsg(*msg, temp);

    points.resize(temp.size());
    for (size_t i = 0; i < temp.size(); i++) {
      points[i].x = temp[i].y;
      points[i].y = -temp[i].x;
      points[i].z = temp[i].z;
      points[i].intensity = temp[i].snr_db;
      points[i].velocity = temp[i].v_doppler_mps;
    }
  } else {
    throw std::runtime_error("Unsupported point type");
  }
}

void Manager::convert(
  const radar_msgs::msg::RadarScan::ConstSharedPtr msg, pcl::PointCloud<mmWavePoint> & points)
{
  // RadarReturn is spherical (REP-103: azimuth anticlockwise positive, elevation negative below).
  // Some sources (e.g. AWSIM) publish azimuth clockwise positive; flip it back to REP-103.
  const float azimuth_sign = config_.azimuth_clockwise ? -1.0f : 1.0f;
  const float elevation_sign = config_.invert_elevation ? -1.0f : 1.0f;
  points.resize(msg->returns.size());
  for (size_t i = 0; i < msg->returns.size(); i++) {
    const auto & r = msg->returns[i];
    const float azimuth = azimuth_sign * r.azimuth;
    const float elevation = elevation_sign * r.elevation;
    const float cos_el = std::cos(elevation);
    points[i].x = r.range * cos_el * std::cos(azimuth);
    points[i].y = r.range * cos_el * std::sin(azimuth);
    points[i].z = r.range * std::sin(elevation);
    points[i].intensity = r.amplitude;
    points[i].velocity = r.doppler_velocity;
  }
}

void Manager::preprocess(const pcl::PointCloud<mmWavePoint> & points)
{
  debug_msg_.n_points_in = points.size();

  // Filter the pointcloud
  valid_targets_.clear();
  valid_targets_.reserve(points.size());
  pcl::PointCloud<mmWavePoint> valid_points;
  valid_points.reserve(points.size());
  for (const auto & point : points) {
    // NaN filter
    if (
      std::isnan(point.x) || std::isnan(point.y) || std::isnan(point.z) ||
      std::isnan(point.intensity) || std::isnan(point.velocity)) {
      logger_->trace("Point contains NaN values. Skipping this point.");
      continue;
    }

    if (point.intensity < config_.filter_min_db) {
      continue;
    }

    // calculate metrics for filtering
    const double range = point.getVector3fMap().norm();
    if (range < config_.range_min || range > config_.range_max) {
      continue;
    }

    const double azimuth = std::atan2(point.y, point.x);
    if (std::abs(azimuth) > deg2rad(config_.threshold_azimuth_deg)) {
      continue;
    }

    const double elevation = std::atan2(point.z, std::sqrt(point.x * point.x + point.y * point.y));
    if (std::abs(elevation) > deg2rad(config_.threshold_elevation_deg)) {
      continue;
    }

    valid_targets_.emplace_back(
      point.x, point.y, point.z, range, azimuth, elevation, point.velocity, point.intensity);
    valid_points.push_back(point);
  }

  // Publish the filtered pointcloud
  publishCloud(pub_filtered_points_, valid_points, config_.base.sensor_frame, corrected_ts_);

  logger_->debug("Valid targets: {}", valid_targets_.size());
}

void Manager::getFactors(gtsam::NonlinearFactorGraph & new_factors) {}

void declare_config(ManagerConfig & config)
{
  using namespace config;
  name("Radar Manager Config");

  // Declare common sensor manager config fields
  declare_sensor_manager_config_base(config.base, "radar");

  // Declare radar-specific fields
  {
    NameSpace ns("radar");
    {
      NameSpace ns("manager");
      field(config.msg_type, "msg_type", "auto|pointcloud2|radar_scan");
      field(config.imu_wait_timeout_s, "imu_wait_timeout_s", "s");
      field(config.auto_detect_period_s, "auto_detect_period_s", "s");
      field(config.azimuth_clockwise, "azimuth_clockwise", "bool");
      field(config.invert_elevation, "invert_elevation", "bool");
      field(config.is_exposure_compensated, "is_exposure_compensated", "bool");
      field(config.range_min, "range_min", "m");
      field(config.range_max, "range_max", "m");
      field(config.threshold_azimuth_deg, "threshold_azimuth_deg", "deg");
      field(config.threshold_elevation_deg, "threshold_elevation_deg", "deg");
      field(config.filter_min_db, "filter_min_db", "dB");
      field(config.frame_ms, "frame_ms", "float");
      field(config.noise_sigma, "noise_sigma", "float");
    }
  }

  checkCondition(
    config.msg_type == "auto" || config.msg_type == "pointcloud2" ||
      config.msg_type == "radar_scan",
    "radar.manager.msg_type must be one of 'auto', 'pointcloud2' or 'radar_scan'");
  check(config.auto_detect_period_s, GT, 0.0f, "auto_detect_period_s");
}

}  // namespace radar
}  // namespace mimosa
