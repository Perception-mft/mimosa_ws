// Copyright (c) 2025, Autonomous Robots Lab, Norwegian University of Science and Technology
// All rights reserved.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_ros/static_transform_broadcaster.h>

namespace
{
cv::Matx33d quaternionToRotation(const std::vector<double> & pose)
{
  const double norm = std::sqrt(
    pose[3] * pose[3] + pose[4] * pose[4] + pose[5] * pose[5] + pose[6] * pose[6]);
  if (norm < 1.0e-12) {
    throw std::invalid_argument("camera_projection pose quaternion must be non-zero");
  }
  const double x = pose[3] / norm;
  const double y = pose[4] / norm;
  const double z = pose[5] / norm;
  const double w = pose[6] / norm;
  return cv::Matx33d(
    1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),
    2.0 * (x * z + y * w), 2.0 * (x * y + z * w),
    1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
    2.0 * (x * z - y * w), 2.0 * (y * z + x * w),
    1.0 - 2.0 * (x * x + y * y));
}

cv::Vec3d translation(const std::vector<double> & pose)
{
  return cv::Vec3d(pose[0], pose[1], pose[2]);
}

struct VoxelKey
{
  int64_t x;
  int64_t y;
  int64_t z;

  bool operator==(const VoxelKey & other) const
  {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct VoxelKeyHash
{
  size_t operator()(const VoxelKey & key) const
  {
    size_t seed = std::hash<int64_t>{}(key.x);
    seed ^= std::hash<int64_t>{}(key.y) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    seed ^= std::hash<int64_t>{}(key.z) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    return seed;
  }
};

struct ColoredPoint
{
  float x;
  float y;
  float z;
  uint8_t r;
  uint8_t g;
  uint8_t b;
};
}  // namespace

class CameraProjectionNode : public rclcpp::Node
{
public:
  CameraProjectionNode()
  : Node(
      "camera_projection_node",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)),
    static_tf_broadcaster_(*this)
  {
    const auto image_topic = parameter<std::string>(
      "camera_projection.image_topic", "/sensing/camera/front/rgb/image_raw");
    const auto camera_info_topic = parameter<std::string>(
      "camera_projection.camera_info_topic", "/sensing/camera/front/rgb/camera_info");
    const auto lidar_topic = parameter<std::string>(
      "camera_projection.lidar_topic", "/sensing/lidar/Front/pointcloud_raw");
    const auto output_topic = parameter<std::string>(
      "camera_projection.output_topic", "camera_projection/colored_points");
    const auto odometry_topic = parameter<std::string>(
      "camera_projection.odometry_topic", "graph/odometry");
    body_frame_ = parameter<std::string>("body_frame", "mimosa_body");
    camera_frame_ = parameter<std::string>(
      "camera_projection.camera_frame", "mimosa_camera_front_optical");
    max_time_difference_ = parameter<double>("camera_projection.max_time_difference", 0.35);
    max_pose_time_difference_ =
      parameter<double>("camera_projection.max_pose_time_difference", 0.5);
    map_voxel_size_ = parameter<double>("camera_projection.map_voxel_size", 0.1);
    map_publish_interval_ = parameter<double>("camera_projection.map_publish_interval", 1.0);
    max_map_points_ = static_cast<size_t>(
      parameter<int64_t>("camera_projection.max_map_points", 2000000));
    map_frame_ = parameter<std::string>("map_frame", "mimosa_map");
    if (map_voxel_size_ <= 0.0 || map_publish_interval_ < 0.0 || max_map_points_ == 0) {
      throw std::invalid_argument("camera projection map parameters must be positive");
    }

    // T_B_S maps LiDAR coordinates into the body frame. T_B_C maps camera-optical
    // coordinates into the body frame. The default quaternion is RPY(-90, 0, -90 deg),
    // the conventional ROS body/link to optical-frame orientation.
    const auto lidar_pose = poseParameter(
      "lidar.T_B_S", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});
    camera_pose_ = poseParameter(
      "camera_projection.T_B_C", {1.7, 0.0, 0.6, -0.5, 0.5, -0.5, 0.5});
    R_B_L_ = quaternionToRotation(lidar_pose);
    t_B_L_ = translation(lidar_pose);
    R_C_B_ = quaternionToRotation(camera_pose_).t();
    t_B_C_ = translation(camera_pose_);

    auto input_qos = rclcpp::SensorDataQoS();
    if (parameter<bool>("camera_projection.reliable_qos", false)) {
      input_qos.reliable();
    }
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      image_topic, input_qos,
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        image_buffer_.push_back(std::move(msg));
        while (image_buffer_.size() > image_buffer_size_) {
          image_buffer_.pop_front();
        }
      });
    camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      camera_info_topic, input_qos,
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        latest_camera_info_ = std::move(msg);
      });
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      lidar_topic, input_qos,
      std::bind(&CameraProjectionNode::cloudCallback, this, std::placeholders::_1));
    odometry_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odometry_topic, rclcpp::QoS(100),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        odometry_buffer_.push_back(std::move(msg));
        while (odometry_buffer_.size() > odometry_buffer_size_) {
          odometry_buffer_.pop_front();
        }
      });
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic, 1);

    publishCameraTransform();
    RCLCPP_INFO(
      get_logger(),
      "Building a camera-colored map from %s and %s using calibration %s and poses %s; "
      "publishing %s",
      lidar_topic.c_str(), image_topic.c_str(), camera_info_topic.c_str(),
      odometry_topic.c_str(), cloud_pub_->get_topic_name());
  }

private:
  template<typename T>
  T parameter(const std::string & name, const T & default_value)
  {
    if (!has_parameter(name)) {
      return declare_parameter<T>(name, default_value);
    }
    return get_parameter(name).get_value<T>();
  }

  std::vector<double> poseParameter(
    const std::string & name, const std::vector<double> & default_value)
  {
    auto value = parameter<std::vector<double>>(name, default_value);
    if (value.size() != 7) {
      throw std::invalid_argument(name + " must contain [x, y, z, qx, qy, qz, qw]");
    }
    return value;
  }

  void publishCameraTransform()
  {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = now();
    transform.header.frame_id = body_frame_;
    transform.child_frame_id = camera_frame_;
    transform.transform.translation.x = camera_pose_[0];
    transform.transform.translation.y = camera_pose_[1];
    transform.transform.translation.z = camera_pose_[2];
    transform.transform.rotation.x = camera_pose_[3];
    transform.transform.rotation.y = camera_pose_[4];
    transform.transform.rotation.z = camera_pose_[5];
    transform.transform.rotation.w = camera_pose_[6];
    static_tf_broadcaster_.sendTransform(transform);
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud)
  {
    sensor_msgs::msg::Image::ConstSharedPtr image;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr info;
    nav_msgs::msg::Odometry::ConstSharedPtr odometry;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      info = latest_camera_info_;
      if (!image_buffer_.empty()) {
        const auto cloud_time = rclcpp::Time(cloud->header.stamp);
        image = *std::min_element(
          image_buffer_.begin(), image_buffer_.end(),
          [&cloud_time](const auto & left, const auto & right) {
            return std::abs((cloud_time - rclcpp::Time(left->header.stamp)).nanoseconds()) <
                   std::abs((cloud_time - rclcpp::Time(right->header.stamp)).nanoseconds());
          });
      }
      if (!odometry_buffer_.empty()) {
        const auto cloud_time = rclcpp::Time(cloud->header.stamp);
        odometry = *std::min_element(
          odometry_buffer_.begin(), odometry_buffer_.end(),
          [&cloud_time](const auto & left, const auto & right) {
            return std::abs((cloud_time - rclcpp::Time(left->header.stamp)).nanoseconds()) <
                   std::abs((cloud_time - rclcpp::Time(right->header.stamp)).nanoseconds());
          });
      }
    }
    if (!image || !info || !odometry) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Waiting for camera image, camera_info, and graph odometry");
      return;
    }

    const double time_difference = std::abs(
      (rclcpp::Time(cloud->header.stamp) - rclcpp::Time(image->header.stamp)).seconds());
    if (max_time_difference_ >= 0.0 && time_difference > max_time_difference_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Camera image and LiDAR cloud differ by %.3f s (limit %.3f s)",
        time_difference, max_time_difference_);
      return;
    }
    const double pose_time_difference = std::abs(
      (rclcpp::Time(cloud->header.stamp) - rclcpp::Time(odometry->header.stamp)).seconds());
    if (max_pose_time_difference_ >= 0.0 && pose_time_difference > max_pose_time_difference_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "LiDAR cloud and map pose differ by %.3f s (limit %.3f s)",
        pose_time_difference, max_pose_time_difference_);
      return;
    }
    if (info->k[0] <= 0.0 || info->k[4] <= 0.0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "camera_info has invalid intrinsics");
      return;
    }

    cv_bridge::CvImageConstPtr cv_image;
    try {
      cv_image = cv_bridge::toCvShare(image, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception & error) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "Cannot convert camera image: %s", error.what());
      return;
    }

    std::vector<cv::Point3f> lidar_points;
    std::vector<cv::Point3f> camera_points;
    lidar_points.reserve(static_cast<size_t>(cloud->width) * cloud->height);
    camera_points.reserve(static_cast<size_t>(cloud->width) * cloud->height);
    try {
      sensor_msgs::PointCloud2ConstIterator<float> x(*cloud, "x");
      sensor_msgs::PointCloud2ConstIterator<float> y(*cloud, "y");
      sensor_msgs::PointCloud2ConstIterator<float> z(*cloud, "z");
      for (; x != x.end(); ++x, ++y, ++z) {
        if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) {
          continue;
        }
        const cv::Vec3d point_lidar(*x, *y, *z);
        const cv::Vec3d point_camera = R_C_B_ * (R_B_L_ * point_lidar + t_B_L_ - t_B_C_);
        if (point_camera[2] <= 0.0) {
          continue;
        }
        lidar_points.emplace_back(*x, *y, *z);
        camera_points.emplace_back(point_camera);
      }
    } catch (const std::runtime_error & error) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "Invalid input point cloud: %s", error.what());
      return;
    }

    cv::Matx33d camera_matrix(
      info->k[0], info->k[1], info->k[2], info->k[3], info->k[4], info->k[5],
      info->k[6], info->k[7], info->k[8]);
    cv::Mat distortion;
    const auto distortion_size = info->d.size();
    if (info->distortion_model == "equidistant") {
      if (distortion_size == 4) {
        distortion = cv::Mat(info->d, true);
      } else {
        distortion = cv::Mat::zeros(4, 1, CV_64F);
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Ignoring invalid equidistant distortion vector with %zu coefficients",
          distortion_size);
      }
    } else {
      const bool supported_size =
        distortion_size == 4 || distortion_size == 5 || distortion_size == 8 ||
        distortion_size == 12 || distortion_size == 14;
      if (supported_size) {
        distortion = cv::Mat(info->d, true);
      } else if (info->distortion_model == "plumb_bob" && distortion_size > 5) {
        // Some simulators append non-standard values to the five plumb_bob
        // coefficients. OpenCV rejects that shape, so use the standard prefix.
        const std::vector<double> plumb_bob(info->d.begin(), info->d.begin() + 5);
        distortion = cv::Mat(plumb_bob, true);
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Using the first 5 of %zu plumb_bob distortion coefficients", distortion_size);
      } else if (distortion_size > 0) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Ignoring unsupported distortion vector with %zu coefficients",
          distortion_size);
      }
    }
    std::vector<cv::Point2f> image_points;
    try {
      if (info->distortion_model == "equidistant") {
        cv::fisheye::projectPoints(
          camera_points, image_points, cv::Vec3d::all(0.0), cv::Vec3d::all(0.0),
          camera_matrix, distortion);
      } else {
        cv::projectPoints(
          camera_points, cv::Vec3d::all(0.0), cv::Vec3d::all(0.0), camera_matrix,
          distortion, image_points);
      }
    } catch (const cv::Exception & error) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "Camera projection failed: %s", error.what());
      return;
    }

    std::vector<size_t> visible;
    visible.reserve(image_points.size());
    for (size_t index = 0; index < image_points.size(); ++index) {
      const int u = static_cast<int>(std::lround(image_points[index].x));
      const int v = static_cast<int>(std::lround(image_points[index].y));
      if (u >= 0 && v >= 0 && u < cv_image->image.cols && v < cv_image->image.rows) {
        visible.push_back(index);
      }
    }

    const auto & map_pose = odometry->pose.pose;
    const std::vector<double> pose_vector = {
      map_pose.position.x, map_pose.position.y, map_pose.position.z,
      map_pose.orientation.x, map_pose.orientation.y, map_pose.orientation.z,
      map_pose.orientation.w};
    const cv::Matx33d R_M_B = quaternionToRotation(pose_vector);
    const cv::Vec3d t_M_B = translation(pose_vector);
    for (const size_t index : visible) {
      const int u = static_cast<int>(std::lround(image_points[index].x));
      const int v = static_cast<int>(std::lround(image_points[index].y));
      const cv::Vec3b color = cv_image->image.at<cv::Vec3b>(v, u);
      const cv::Vec3d point_lidar(
        lidar_points[index].x, lidar_points[index].y, lidar_points[index].z);
      const cv::Vec3d point_map = R_M_B * (R_B_L_ * point_lidar + t_B_L_) + t_M_B;
      const VoxelKey key{
        static_cast<int64_t>(std::floor(point_map[0] / map_voxel_size_)),
        static_cast<int64_t>(std::floor(point_map[1] / map_voxel_size_)),
        static_cast<int64_t>(std::floor(point_map[2] / map_voxel_size_))};
      auto existing = colored_map_.find(key);
      if (existing != colored_map_.end() || colored_map_.size() < max_map_points_) {
        colored_map_[key] = ColoredPoint{
          static_cast<float>(point_map[0]), static_cast<float>(point_map[1]),
          static_cast<float>(point_map[2]), color[2], color[1], color[0]};
      }
    }

    const auto now_steady = std::chrono::steady_clock::now();
    if (last_map_publish_time_.time_since_epoch().count() != 0 &&
      std::chrono::duration<double>(now_steady - last_map_publish_time_).count() <
      map_publish_interval_)
    {
      return;
    }
    last_map_publish_time_ = now_steady;

    sensor_msgs::msg::PointCloud2 output;
    output.header.stamp = cloud->header.stamp;
    output.header.frame_id = map_frame_;
    sensor_msgs::PointCloud2Modifier modifier(output);
    modifier.setPointCloud2FieldsByString(2, "xyz", "rgb");
    modifier.resize(colored_map_.size());
    sensor_msgs::PointCloud2Iterator<float> out_x(output, "x");
    sensor_msgs::PointCloud2Iterator<float> out_y(output, "y");
    sensor_msgs::PointCloud2Iterator<float> out_z(output, "z");
    sensor_msgs::PointCloud2Iterator<uint8_t> out_r(output, "r");
    sensor_msgs::PointCloud2Iterator<uint8_t> out_g(output, "g");
    sensor_msgs::PointCloud2Iterator<uint8_t> out_b(output, "b");
    for (const auto & entry : colored_map_) {
      const auto & point = entry.second;
      *out_x = point.x;
      *out_y = point.y;
      *out_z = point.z;
      *out_r = point.r;
      *out_g = point.g;
      *out_b = point.b;
      ++out_x;
      ++out_y;
      ++out_z;
      ++out_r;
      ++out_g;
      ++out_b;
    }
    cloud_pub_->publish(output);
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Published camera-colored map with %zu voxels (%zu colored points in current scan)",
      colored_map_.size(), visible.size());
  }

  std::mutex data_mutex_;
  static constexpr size_t image_buffer_size_ = 30;
  static constexpr size_t odometry_buffer_size_ = 500;
  std::deque<sensor_msgs::msg::Image::ConstSharedPtr> image_buffer_;
  std::deque<nav_msgs::msg::Odometry::ConstSharedPtr> odometry_buffer_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr latest_camera_info_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  tf2_ros::StaticTransformBroadcaster static_tf_broadcaster_;
  std::string body_frame_;
  std::string camera_frame_;
  std::string map_frame_;
  double max_time_difference_ = 0.35;
  double max_pose_time_difference_ = 0.5;
  double map_voxel_size_ = 0.1;
  double map_publish_interval_ = 1.0;
  size_t max_map_points_ = 2000000;
  std::unordered_map<VoxelKey, ColoredPoint, VoxelKeyHash> colored_map_;
  std::chrono::steady_clock::time_point last_map_publish_time_;
  std::vector<double> camera_pose_;
  cv::Matx33d R_B_L_ = cv::Matx33d::eye();
  cv::Matx33d R_C_B_ = cv::Matx33d::eye();
  cv::Vec3d t_B_L_ = cv::Vec3d::all(0.0);
  cv::Vec3d t_B_C_ = cv::Vec3d::all(0.0);
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CameraProjectionNode>());
  rclcpp::shutdown();
  return 0;
}
