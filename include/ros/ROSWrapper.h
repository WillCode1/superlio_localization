#ifndef ROSWRAPPER_HPP_
#define ROSWRAPPER_HPP_

#include <deque>
#include <vector>

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/callback_group.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#ifdef SUPERLIO_HAS_LIVOX
#include <livox_ros_driver2/msg/custom_msg.hpp>
#endif
#include <pcl_conversions/pcl_conversions.h>

#include "lio/params.h"
#include "basic/alias.h"
#include "basic/Manifold.h"
#include "common/ds.h"

#include "lio/ESKF.h"

class PriorMap;
class Relocalization;

namespace LI2Sup{

class LocalizationMonitor;

void LoadParamFromRos(rclcpp::Node& node);

class ROSWrapper : public rclcpp::Node {
public:
  explicit ROSWrapper(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~ROSWrapper(){};
  using Ptr = std::shared_ptr<ROSWrapper>;
  bool sync_measure(MeasureGroup&);

  void setMonitor(const std::shared_ptr<LocalizationMonitor>& monitor) { monitor_ = monitor; }
  void setESKF(ESKF::Ptr& eskf) { eskf_ = eskf;}

  void clear(){
    path_.poses.clear();
    last_path_point_ = BASIC::V3(0, 0, -100);
    lidar_buffer_.clear();
    imu_buffer_.clear();
    lidar_pushed_ = false;
    last_timestamp_imu_ = -1.0;
    last_timestamp_lidar_ = -1.0;
  }

  void pub_odom(const NavState&);
  void pub_cloud_world(const BASIC::CloudPtr& pc, double time);

  void set_global_map(const BASIC::CloudPtr& global_map);

  void set_initial_data(Relocalization &reloc);

  /// Optional GNSS prior feed for relocalization (relocalization.use_gnss).
  void set_gnss_data(Relocalization &reloc);

  void load_localization_params(PriorMap &prior);

  rclcpp::CallbackGroup::SharedPtr getSensorCallbackGroup() {
    return cb_sensor_;
  }

private:
  void enqueueLidar(const LidarData& scan);
  void imuHandler(const sensor_msgs::msg::Imu::SharedPtr msg);
#ifdef SUPERLIO_HAS_LIVOX
  void livoxHandler(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg);
#endif
  void stdMsgHandler(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

  void setupIO();

private:
  rclcpp::CallbackGroup::SharedPtr cb_sensor_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
#ifdef SUPERLIO_HAS_LIVOX
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_lidar_;
#endif
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_lidar_std_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_gnss_;

  /// relocalization
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
  bool gnss_has_heading_ = true;
  bool use_gnss_ = false;
  std::string gnss_topic_ = "/gnss/odom";
  bool print_pose_ = false;   /// publish.print_pose: echo the world pose to the terminal

  std::deque<IMUData>   imu_buffer_;
  std::deque<LidarData> lidar_buffer_;
  bool lidar_pushed_ = false;
  double last_timestamp_imu_ = -1.0;
  double last_timestamp_lidar_ = -1.0;

  std::shared_ptr<LocalizationMonitor> monitor_;
  ESKF::Ptr eskf_{nullptr};

  nav_msgs::msg::Path path_;
  geometry_msgs::msg::PoseStamped msg2uav_;
  sensor_msgs::msg::PointCloud2 global_map_msg_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr global_map_pub_;
  rclcpp::TimerBase::SharedPtr global_map_timer_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  BASIC::V3 last_path_point_ = BASIC::V3(0, 0, -100);

/// output.
private:
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;       /// lidar fre --> IMU frame
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_lidar_localization_; /// world -> lidar
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_imu_odom_;   /// IMU fre   --> IMU frame
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_robo_odom_;  /// IMU fre   --> Robot frame
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_world_;

};

} // namespace END.

#endif
