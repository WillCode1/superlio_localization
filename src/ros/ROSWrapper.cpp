#include "ros/ROSWrapper.h"
#include "backend/PriorMap.h"
#include "monitor/localization_monitor.h"

#include <chrono>
#include <stdexcept>

using namespace BASIC;

namespace LI2Sup{

void LoadParamFromRos(rclcpp::Node& node)
{
  node.declare_parameter<bool>("lio.eva.timer", false);
  node.get_parameter("lio.eva.timer", g_time_eva);

  node.declare_parameter<std::string>("lio.ros.lidar_topic", "/lidar");
  node.get_parameter("lio.ros.lidar_topic", g_lidar_topic);

  node.declare_parameter<std::string>("lio.ros.imu_topic", "/imu");
  node.get_parameter("lio.ros.imu_topic", g_imu_topic);

  node.declare_parameter<int>("lio.sensor.lidar_type", 0);
  node.get_parameter("lio.sensor.lidar_type", g_lidar_type);

  double temp_range_dis;
  node.declare_parameter<double>("lio.sensor.blind", 0.0);
  node.get_parameter("lio.sensor.blind", temp_range_dis);
  g_blind2 = temp_range_dis * temp_range_dis;

  node.declare_parameter<double>("lio.sensor.maxrange", 100.0);
  node.get_parameter("lio.sensor.maxrange", temp_range_dis);
  g_maxrange2 = temp_range_dis * temp_range_dis;

  node.declare_parameter<int>("lio.sensor.filter_rate", 1);
  node.get_parameter("lio.sensor.filter_rate", g_filter_rate);

  node.declare_parameter<bool>("lio.sensor.enable_downsample", false);
  node.get_parameter("lio.sensor.enable_downsample", g_enable_downsample);

  node.declare_parameter<double>("lio.sensor.voxel_fliter_size", 0.2);
  node.get_parameter("lio.sensor.voxel_fliter_size", g_voxel_fliter_size);

  node.declare_parameter<double>("lio.sensor.gravity_norm", 9.81);
  node.get_parameter("lio.sensor.gravity_norm", g_gravity_norm);

  node.declare_parameter<double>("lio.sensor.imu_na", 0.0);
  node.get_parameter("lio.sensor.imu_na", g_imu_na);

  node.declare_parameter<double>("lio.sensor.imu_ng", 0.0);
  node.get_parameter("lio.sensor.imu_ng", g_imu_ng);

  node.declare_parameter<double>("lio.sensor.imu_nba", 0.0);
  node.get_parameter("lio.sensor.imu_nba", g_imu_nba);

  node.declare_parameter<double>("lio.sensor.imu_nbg", 0.0);
  node.get_parameter("lio.sensor.imu_nbg", g_imu_nbg);

  // ================= extrinsic =================
  std::vector<double> extrinsic_lidar_imu;
  node.declare_parameter<std::vector<double>>(
      "lio.extrinsic.lidar_imu", std::vector<double>{0.,0.,0., 1.,0.,0., 0.,1.,0., 0.,0.,1.});
  node.get_parameter("lio.extrinsic.lidar_imu", extrinsic_lidar_imu);

  if (extrinsic_lidar_imu.size() != 12 || g_filter_rate < 1)
    throw std::invalid_argument("Expected 12 lidar_imu entries and a positive filter_rate");
  V3 __t(extrinsic_lidar_imu[0],
         extrinsic_lidar_imu[1],
         extrinsic_lidar_imu[2]);
  std::vector<scalar> r_data(9);
  for (int i = 0; i < 9; ++i) {
    r_data[i] = static_cast<scalar>(extrinsic_lidar_imu[3 + i]);
  }
  M3 __R(r_data.data());
  g_lidar_imu = SE3(__R, __t);

  std::vector<double> extrinsic_odom_robo;
  node.declare_parameter<std::vector<double>>(
      "lio.extrinsic.odom_robo", std::vector<double>(6, 0.0));
  node.get_parameter("lio.extrinsic.odom_robo", extrinsic_odom_robo);

  if (extrinsic_odom_robo.size() != 6) throw std::invalid_argument("Expected 6 odom_robo entries");
  __t = V3(extrinsic_odom_robo[0],
           extrinsic_odom_robo[1],
           extrinsic_odom_robo[2]);

  auto temp_R =
      Eigen::AngleAxisd(extrinsic_odom_robo[5] * M_PI / 180.0,
                          Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(extrinsic_odom_robo[4] * M_PI / 180.0,
                          Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(extrinsic_odom_robo[3] * M_PI / 180.0,
                          Eigen::Vector3d::UnitX());

  g_odom_robo.R_ = temp_R.cast<scalar>();
  g_odom_robo.R_ = g_odom_robo.R_.transpose().eval();
  g_odom_robo = SE3(g_odom_robo.R_, __t);

  // ================= hash map =================
  node.declare_parameter<int>("lio.hash_map.hash_capacity", 1000000);
  node.get_parameter("lio.hash_map.hash_capacity", g_ivox_capacity);

  node.declare_parameter<double>("lio.hash_map.vox_resolution", 0.5);
  node.get_parameter("lio.hash_map.vox_resolution", g_ivox_resolution);

  // kf
  node.declare_parameter<int>("lio.kf.kf_max_iterations", 0);
  node.get_parameter("lio.kf.kf_max_iterations", g_kf_max_iterations);

  node.declare_parameter<double>("lio.kf.kf_quit_eps", 0.0);
  node.get_parameter("lio.kf.kf_quit_eps", g_kf_quit_eps);

  // visual
  node.declare_parameter<bool>("lio.output.robot", false);
  node.get_parameter("lio.output.robot", g_2_robot);

  node.declare_parameter<bool>("lio.output.map", false);
  node.get_parameter("lio.output.map", g_visual_map);

  node.declare_parameter<bool>("lio.output.dense", false);
  node.get_parameter("lio.output.dense", g_visual_dense);

  node.declare_parameter<int>("lio.output.pub_step", 1);
  node.get_parameter("lio.output.pub_step", g_pub_step);

  if (g_pub_step < 1) throw std::invalid_argument("pub_step must be positive");

  // ================= localization =================
  node.declare_parameter<bool>("lio.localization.update_map", false);
  node.get_parameter("lio.localization.update_map", g_update_map);

  RCLCPP_INFO_STREAM(rclcpp::get_logger("superlio_localization"), GREEN << " ---> [Params]: Load from ROS2 parameter server."
            << RESET);
}


std::string lidarTypeToString(int type) {
  if (type <= 0 || type >= static_cast<int>(LID_TYPE_NAMES.size()) || type == LS16)
    throw std::invalid_argument("Unsupported lio.sensor.lidar_type: " + std::to_string(type));
  return LID_TYPE_NAMES[type];
}


inline bool validPoint(double x, double y, double z)
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
    return false;

  double d2 = x * x + y * y + z * z;
  return (d2 > g_blind2 && d2 < g_maxrange2);
}


inline double stampToSec(const builtin_interfaces::msg::Time& t)
{
  return static_cast<double>(t.sec) +
         static_cast<double>(t.nanosec) * 1e-9;
}


inline builtin_interfaces::msg::Time toRosTime(double t_sec)
{
  builtin_interfaces::msg::Time t;
  t.sec = static_cast<int32_t>(std::floor(t_sec));
  t.nanosec = static_cast<uint32_t>((t_sec - t.sec) * 1e9);
  return t;
}


ROSWrapper::ROSWrapper(const rclcpp::NodeOptions& options)
: rclcpp::Node("relocation_node", options)
{
  LoadParamFromRos(*this);
  const auto lidar_name = lidarTypeToString(g_lidar_type);
  RCLCPP_INFO(get_logger(), "Using LiDAR type: %s", lidar_name.c_str());

  msg2uav_.header.frame_id = "world";
  path_.header.frame_id = "world";

  setupIO();
}


void ROSWrapper::setupIO(){
  //// input ======================================
  cb_sensor_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive);

  rclcpp::SubscriptionOptions sub_opt;
  sub_opt.callback_group = cb_sensor_;

  rclcpp::QoS sensor_qos(2000000);
  sensor_qos.best_effort();

  sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
      g_imu_topic,
      sensor_qos,
      std::bind(&ROSWrapper::imuHandler, this, std::placeholders::_1),
      sub_opt);

  if (g_lidar_type == LID_TYPE::LIVOX) {
#ifdef SUPERLIO_HAS_LIVOX
    sub_lidar_ =
        this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
            g_lidar_topic,
            sensor_qos,
            std::bind(&ROSWrapper::livoxHandler, this, std::placeholders::_1),
            sub_opt);
#else
    throw std::runtime_error("Livox input requires rebuilding with livox_ros_driver2 available");
#endif
  } else {
    sub_lidar_std_ =
        this->create_subscription<sensor_msgs::msg::PointCloud2>(
            g_lidar_topic,
            sensor_qos,
            std::bind(&ROSWrapper::stdMsgHandler, this, std::placeholders::_1),
            sub_opt);
  }

  /// output ======================================
  pub_odom_ = this->create_publisher<nav_msgs::msg::Odometry>(
      "/lio/odom", 100);

  /// Same as fastlio_localization's /lidar_localization: lidar pose in world.
  pub_lidar_localization_ = this->create_publisher<nav_msgs::msg::Odometry>(
      "/lidar_localization", 100);

  if (declare_parameter<bool>("publish.imu_odom", true)) {
    pub_imu_odom_ = create_publisher<nav_msgs::msg::Odometry>("/lio/imu/odom", 10);
    pub_robo_odom_ = create_publisher<nav_msgs::msg::Odometry>("/lio/robo/odom", 10);
  }

  pub_path_ = this->create_publisher<nav_msgs::msg::Path>(
      "/lio/path", 10);

  pub_cloud_world_ =
    this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/lio/cloud_world", 10);

  tf_broadcaster_ =
      std::make_shared<tf2_ros::TransformBroadcaster>(this);

}


void ROSWrapper::imuHandler(const sensor_msgs::msg::Imu::SharedPtr msg){
  IMUData data;
  data.secs = stampToSec(msg->header.stamp);
  data.acc  = V3(msg->linear_acceleration.x,
                 msg->linear_acceleration.y,
                 msg->linear_acceleration.z);
  data.gyr  = V3(msg->angular_velocity.x,
                 msg->angular_velocity.y,
                 msg->angular_velocity.z);

  if (monitor_) {
    if (!monitor_->imu(data)) return;
  } else if (data.secs < last_timestamp_imu_) {
    RCLCPP_WARN_STREAM(rclcpp::get_logger("superlio_localization"), "imu loop back, clear buffer");
    imu_buffer_.clear();
    imu_buffer_.push_back(data);
    last_timestamp_imu_ = data.secs;
    // eskf_->Reset();   // todo:
    return;
  }

  imu_buffer_.push_back(data);
  last_timestamp_imu_ = data.secs;
  if (monitor_ && monitor_->limitSensorBuffers()) {
    while (imu_buffer_.size() > 2000) imu_buffer_.pop_front();
    if (monitor_->state() == LocalizationMonitor::State::SensorError) return;
  }

  // Only the IMU-rate outputs need forward prediction. LIO uses the buffer above.
  if (!pub_imu_odom_) return;

  DynamicState imu_state, robo_state;
  // Keep the forward predictor primed during initialization, but publish only trusted poses.
  if(eskf_->Predict(data, imu_state, robo_state)){
    if (monitor_ && monitor_->state() != LocalizationMonitor::State::Normal) return;
    nav_msgs::msg::Odometry odom_imu, odom_robo;

    {
      odom_imu.pose.pose.position.x = imu_state.p(0);
      odom_imu.pose.pose.position.y = imu_state.p(1);
      odom_imu.pose.pose.position.z = imu_state.p(2);

      Quat q(imu_state.R);
      q.normalize();

      odom_imu.pose.pose.orientation.x = q.x();
      odom_imu.pose.pose.orientation.y = q.y();
      odom_imu.pose.pose.orientation.z = q.z();
      odom_imu.pose.pose.orientation.w = q.w();

      odom_imu.twist.twist.linear.x = imu_state.v(0);
      odom_imu.twist.twist.linear.y = imu_state.v(1);
      odom_imu.twist.twist.linear.z = imu_state.v(2);

      odom_imu.twist.twist.angular.x = imu_state.w(0);
      odom_imu.twist.twist.angular.y = imu_state.w(1);
      odom_imu.twist.twist.angular.z = imu_state.w(2);
    }

    {
      odom_robo.pose.pose.position.x = robo_state.p(0);
      odom_robo.pose.pose.position.y = robo_state.p(1);
      odom_robo.pose.pose.position.z = robo_state.p(2);

      Quat q(robo_state.R);
      q.normalize();

      odom_robo.pose.pose.orientation.x = q.x();
      odom_robo.pose.pose.orientation.y = q.y();
      odom_robo.pose.pose.orientation.z = q.z();
      odom_robo.pose.pose.orientation.w = q.w();
    }

    odom_imu.header.stamp = msg->header.stamp;
    odom_robo.header.stamp = msg->header.stamp;
    odom_imu.header.frame_id = "world";
    odom_robo.header.frame_id = "world";
    odom_imu.child_frame_id = "imu";
    odom_robo.child_frame_id = "base_link";
    pub_imu_odom_->publish(odom_imu);
    pub_robo_odom_->publish(odom_robo);
  }
}


#ifdef SUPERLIO_HAS_LIVOX
void ROSWrapper::livoxHandler(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg){
  if (monitor_ && !monitor_->lidarPoints(msg->point_num, stampToSec(msg->header.stamp))) return;
  if ((!monitor_ && msg->point_num < 10) || msg->point_num > msg->points.size()) {
    if (monitor_) monitor_->lidar(LidarData{});
    return;
  }
  LidarData lidar_data;
  std::size_t ptsize = msg->point_num;
  lidar_data.pc.reset(new pcl::PointCloud<LI2Sup::PointXTZIT>());
  lidar_data.pc->reserve(ptsize / g_filter_rate + 1);

  double offset_time = 0.0;
  for(std::size_t _i = 0; _i < ptsize; _i += g_filter_rate){
    auto& pt = msg->points[_i];
    auto tag = pt.tag & 0x30;
    if (tag == 0x10 || tag == 0x00){
      auto dis = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
      if(dis > g_blind2 && dis < g_maxrange2){
        offset_time = pt.offset_time * 1e-9;
        lidar_data.pc->emplace_back(pt.x, pt.y, pt.z, pt.reflectivity, offset_time);
      }
    }
  }
  lidar_data.start_time = stampToSec(msg->header.stamp);
  lidar_data.end_time   = lidar_data.start_time + offset_time;
  enqueueLidar(lidar_data);
}


#endif

void ROSWrapper::stdMsgHandler(const sensor_msgs::msg::PointCloud2::SharedPtr msg){
  const size_t raw_points = size_t(msg->width) * msg->height;
  if (monitor_ && !monitor_->lidarPoints(raw_points, stampToSec(msg->header.stamp))) return;
  if (msg->data.size() < 10 || !msg->width || !msg->height || !msg->point_step ||
      size_t(msg->row_step) < size_t(msg->width) * msg->point_step ||
      msg->data.size() < size_t(msg->row_step) * msg->height) {
    if (monitor_) monitor_->lidar(LidarData{});
    return;
  }

  LidarData lidar_data;
  lidar_data.pc.reset(new pcl::PointCloud<LI2Sup::PointXTZIT>());

  double offset_time = 0.0;

  switch (g_lidar_type) {

  case LID_TYPE::HESAI16:
  {
    pcl::PointCloud<hesai_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
    if (pl_orig.empty()) {
      if (monitor_) monitor_->lidar(LidarData{});
      return;
    }
    const double time_begin = pl_orig.points[0].timestamp;
    lidar_data.start_time = time_begin;
    for(std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate)
    {
      auto& pt = pl_orig.points[i];
      if (!validPoint(pt.x, pt.y, pt.z)) continue;
      offset_time = pt.timestamp - time_begin;
      lidar_data.pc->emplace_back(
          pt.x, pt.y, pt.z, pt.intensity, offset_time);
    }
    lidar_data.end_time = time_begin + offset_time;
    break;
  }
  case LID_TYPE::VEL_NCLT:
  {
    pcl::PointCloud<NCLT::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
    lidar_data.start_time = stampToSec(msg->header.stamp);

    for(std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate){
      auto& pt = pl_orig.points[i];
      if (!validPoint(pt.x, pt.y, pt.z)) continue;
      offset_time = pt.time * 1e-6;
      lidar_data.pc->emplace_back(
          pt.x, pt.y, pt.z, 1.0, offset_time);
    }
    lidar_data.end_time = lidar_data.start_time + offset_time;
    break;
  }
  case LID_TYPE::VELO16:
  case LID_TYPE::VELO32:
  {
    pcl::PointCloud<velodyne_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
    lidar_data.start_time = stampToSec(msg->header.stamp);

    for(std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate){
      auto& pt = pl_orig.points[i];
      if (!validPoint(pt.x, pt.y, pt.z)) continue;
      offset_time = pt.time;
      lidar_data.pc->emplace_back(
          pt.x, pt.y, pt.z, pt.intensity, offset_time);
    }
    lidar_data.end_time = lidar_data.start_time + offset_time;
    break;
  }
  case OUSTER:
  {
    pcl::PointCloud<ouster_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
    lidar_data.start_time = stampToSec(msg->header.stamp);

    for(std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate){
      auto& pt = pl_orig.points[i];
      if (!validPoint(pt.x, pt.y, pt.z)) continue;
      offset_time = pt.t * 1e-9;
      lidar_data.pc->emplace_back(
          pt.x, pt.y, pt.z, pt.intensity, offset_time);
    }
    lidar_data.end_time = lidar_data.start_time + offset_time;
    break;
  }
  default:
    return;
  }

  enqueueLidar(lidar_data);
}


void ROSWrapper::enqueueLidar(const LidarData& scan) {
  if (monitor_) {
    if (!monitor_->lidar(scan)) return;
    // An empty filtered cloud cannot be synchronized, but is not a short raw packet.
    if (scan.pc->empty()) return;
    if (monitor_->limitSensorBuffers() && lidar_buffer_.size() >= 20) {
      while (lidar_buffer_.size() >= 20) lidar_buffer_.pop_front();
      lidar_pushed_ = false;
    }
  }
  lidar_buffer_.push_back(scan);
}

bool ROSWrapper::sync_measure(MeasureGroup& meas){
  if (lidar_buffer_.empty() || imu_buffer_.empty()) {
    return false;
  }

  if (!lidar_pushed_) {
    meas.lidar = lidar_buffer_.front();
    lidar_pushed_ = true;
  }

  if(last_timestamp_lidar_ > meas.lidar.end_time){
    lidar_buffer_.pop_front();
    lidar_pushed_ = false;
    return false;
  }

  if (last_timestamp_imu_ < meas.lidar.end_time) {
    return false;
  }

  double imu_time = imu_buffer_.front().secs;
  meas.imu.clear();
  while ((!imu_buffer_.empty()) && (imu_time < meas.lidar.end_time)) {
    imu_time = imu_buffer_.front().secs;
    if (imu_time > meas.lidar.end_time) break;
    meas.imu.push_back(imu_buffer_.front());
    imu_buffer_.pop_front();
  }

  last_timestamp_lidar_ = meas.lidar.end_time;
  lidar_buffer_.pop_front();
  lidar_pushed_ = false;
  // Observe sync progress without imposing an extra cutoff on the last IMU timestamp.
  if (monitor_ && !meas.imu.empty())
    monitor_->onSynchronized();
  return true;
}


void ROSWrapper::pub_odom(const NavState& state){
  nav_msgs::msg::Odometry odom;
  odom.header.frame_id = "world";

  odom.header.stamp = toRosTime(state.timestamp);
  odom.pose.pose.position.x = state.p[0];
  odom.pose.pose.position.y = state.p[1];
  odom.pose.pose.position.z = state.p[2];

  V4 temp_q = state.R.coeffs();
  odom.pose.pose.orientation.x = temp_q[0];
  odom.pose.pose.orientation.y = temp_q[1];
  odom.pose.pose.orientation.z = temp_q[2];
  odom.pose.pose.orientation.w = temp_q[3];

  odom.twist.twist.linear.x = state.v[0];
  odom.twist.twist.linear.y = state.v[1];
  odom.twist.twist.linear.z = state.v[2];

  odom.child_frame_id = "imu";
  pub_odom_->publish(odom);    // imu frame -> lidar frequency

  V3 lidar_position = state.R.R_ * g_lidar_imu.t_ + state.p;
  M3 lidar_rotation = state.R.R_ * g_lidar_imu.R_;
  Quat lidar_quat(lidar_rotation);
  lidar_quat.normalize();

  V3 robo_position = state.R.R_ * g_odom_robo.t_ + state.p;
  M3 robo_rotation = state.R.R_ * g_odom_robo.R_;
  Quat robo_quat(robo_rotation);
  robo_quat.normalize();

  /// Current pose in the world frame, semantic-compatible with
  /// fastlio_localization's /lidar_localization (world -> lidar).
  {
    nav_msgs::msg::Odometry lidar_odom;
    lidar_odom.header.frame_id = "world";
    lidar_odom.child_frame_id = "lidar";
    lidar_odom.header.stamp = odom.header.stamp;
    lidar_odom.pose.pose.position.x = lidar_position[0];
    lidar_odom.pose.pose.position.y = lidar_position[1];
    lidar_odom.pose.pose.position.z = lidar_position[2];
    lidar_odom.pose.pose.orientation.w = lidar_quat.w();
    lidar_odom.pose.pose.orientation.x = lidar_quat.x();
    lidar_odom.pose.pose.orientation.y = lidar_quat.y();
    lidar_odom.pose.pose.orientation.z = lidar_quat.z();
    pub_lidar_localization_->publish(lidar_odom);
  }

  /// Debug: echo the current world pose to the terminal at ~1 Hz.
  if (print_pose_)
  {
    static auto last_print = std::chrono::steady_clock::now();
    const auto now = std::chrono::steady_clock::now();
    if (now - last_print >= std::chrono::seconds(1))
    {
      last_print = now;
      const M3D R_robo_d = robo_rotation.cast<double>();
      const V3D rpy = EigenMath::RotationMatrix2RPY(R_robo_d);
      RCLCPP_INFO_STREAM(rclcpp::get_logger("superlio_localization"), "[pose] world->base_link xyz=("
                << robo_position.x() << ", " << robo_position.y() << ", " << robo_position.z()
                << ") rpy(deg)=(" << RAD2DEG(rpy.x()) << ", " << RAD2DEG(rpy.y()) << ", "
                << RAD2DEG(rpy.z()) << ")" << RESET);
    }
  }

  if(g_2_robot){
    static auto pub_msg2uav_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/mavros/vision_pose/pose", 10);
    msg2uav_.header.stamp = odom.header.stamp;
    msg2uav_.pose.position.x = robo_position[0];
    msg2uav_.pose.position.y = robo_position[1];
    msg2uav_.pose.position.z = robo_position[2];
    msg2uav_.pose.orientation.w = robo_quat.w();
    msg2uav_.pose.orientation.x = robo_quat.x();
    msg2uav_.pose.orientation.y = robo_quat.y();
    msg2uav_.pose.orientation.z = robo_quat.z();
    pub_msg2uav_->publish(msg2uav_);
  }

  if((last_path_point_ - robo_position).norm() > 0.1)
  {
    path_.header.stamp = odom.header.stamp;
    geometry_msgs::msg::PoseStamped point;
    point.pose = odom.pose.pose;
    path_.poses.push_back(point);
    if (path_.poses.size() >= 300)
    {
        path_.poses.erase(path_.poses.begin());
    }
    pub_path_->publish(path_);
    last_path_point_ = robo_position;
  }

  geometry_msgs::msg::TransformStamped tf_msg;

  tf_msg.header.stamp = odom.header.stamp;
  tf_msg.header.frame_id = "world";
  tf_msg.child_frame_id = "base_link";

  tf_msg.transform.translation.x = robo_position[0];
  tf_msg.transform.translation.y = robo_position[1];
  tf_msg.transform.translation.z = robo_position[2];

  tf_msg.transform.rotation.x = robo_quat.x();
  tf_msg.transform.rotation.y = robo_quat.y();
  tf_msg.transform.rotation.z = robo_quat.z();
  tf_msg.transform.rotation.w = robo_quat.w();
  tf_broadcaster_->sendTransform(tf_msg);
}


void ROSWrapper::pub_cloud_world(const CloudPtr& pc, double time){
  sensor_msgs::msg::PointCloud2 cloud;
  pcl::toROSMsg(*pc, cloud);
  cloud.header.frame_id = "world";
  cloud.header.stamp = toRosTime(time);
  pub_cloud_world_->publish(cloud);
}

void ROSWrapper::set_global_map(const BASIC::CloudPtr& global_map){
  pcl::toROSMsg(*global_map, global_map_msg_);
  global_map_msg_.header.frame_id = "world";

  global_map_pub_ =
    this->create_publisher<sensor_msgs::msg::PointCloud2>(
          "/lio/global_map", 10);

  global_map_timer_ =
    this->create_wall_timer(
      std::chrono::seconds(1),
      [this]() {
        static int count = -1;
        static int publish_interval = 1;

        count++;
        if (count % publish_interval != 0) {
          return;
        }

        count = 0;
        publish_interval++;
        if (publish_interval > 10) {
          publish_interval = 10;
        }
        global_map_msg_.header.stamp = this->now();
        global_map_pub_->publish(global_map_msg_);
      });
}


void ROSWrapper::set_initial_data(Relocalization &reloc)
{
  initial_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 1, [&reloc](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
        const auto &pos = msg->pose.pose.position;
        const auto &ori = msg->pose.pose.orientation;
        QD rotation(ori.w, ori.x, ori.y, ori.z);
        if (!std::isfinite(rotation.norm()) || rotation.norm() < 1e-8) return;
        const V3D rpy = EigenMath::RotationMatrix2RPY(rotation.normalized().toRotationMatrix());
        reloc.request_manual_pose(V3D(pos.x, pos.y, pos.z), rpy.z());
      });
}

void ROSWrapper::set_gnss_data(Relocalization &reloc)
{
  if (!use_gnss_) {
    RCLCPP_INFO_STREAM(rclcpp::get_logger("superlio_localization"), YELLOW << " ---> GNSS prior disabled (relocalization.use_gnss = false)." << RESET);
    return;
  }

  if (!sub_gnss_) {
    // Position in map metres, not geographic coordinates.
    sub_gnss_ = create_subscription<nav_msgs::msg::Odometry>(
        gnss_topic_, 10, [this, &reloc](const nav_msgs::msg::Odometry::SharedPtr msg) {
          const auto &pos = msg->pose.pose.position;
          const auto &ori = msg->pose.pose.orientation;
          const QD q = gnss_has_heading_ ? QD(ori.w, ori.x, ori.y, ori.z) : QD::Identity();
          reloc.set_gnss_pose(
              GnssPose(stampToSec(msg->header.stamp), V3D(pos.x, pos.y, pos.z), q), gnss_has_heading_);
        });
    RCLCPP_INFO_STREAM(rclcpp::get_logger("superlio_localization"), YELLOW << " ---> GNSS prior enabled, topic: " << gnss_topic_
              << " (expects nav_msgs/Odometry in the map frame)" << RESET);
  }
}


void ROSWrapper::load_localization_params(PriorMap &prior)
{
  using std::vector;
  auto &reloc = prior.reloc;
  auto extrinT = declare_parameter("backend.extrinsic_gnss_T", vector<double>{0., 0., 0.});
  auto extrinR = declare_parameter("backend.extrinsic_gnss_R", vector<double>{1.,0.,0., 0.,1.,0., 0.,0.,1.});
  if (extrinT.size() != 3 || extrinR.size() != 9)
    throw std::invalid_argument("Invalid GNSS extrinsic dimensions");
  const V3D extrinT_eigen = Eigen::Map<const V3D>(extrinT.data());
  const M3D extrinR_eigen = Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(extrinR.data());
  prior.map_path = declare_parameter<std::string>("official.map_path", "");
  if (prior.map_path.empty()) throw std::invalid_argument("Set official.map_path to the prior map directory");
  this->declare_parameter("scan_context.lidar_height", 2.0);
  this->declare_parameter("scan_context.sc_dist_thres", 0.5);

  // ---------------------------------------------------------------- relocalization
  this->declare_parameter("relocalization.algorithm_type", std::string("bbs3d"));
  this->declare_parameter("relocalization.use_gnss", false);
  this->declare_parameter("relocalization.gnss_topic", std::string("/gnss/odom"));

  // ---- BBS3D (global search, CPU/OpenMP) ----
  this->declare_parameter("bbs3d.voxelmap_auto_build", true);
  this->declare_parameter("bbs3d.min_level_res", 0.5);
  this->declare_parameter("bbs3d.max_level", 6);
  this->declare_parameter("bbs3d.min_rpy", vector<double>{-0.1, -0.1, 0.0});
  this->declare_parameter("bbs3d.max_rpy", vector<double>{0.1, 0.1, 6.28});
  this->declare_parameter("bbs3d.score_threshold_percentage", 0.9);
  this->declare_parameter("bbs3d.num_threads", 6);
  this->declare_parameter("bbs3d.tar_leaf_size", 0.0);
  this->declare_parameter("bbs3d.src_leaf_size", 2.0);
  this->declare_parameter("bbs3d.min_scan_range", 0.0);
  this->declare_parameter("bbs3d.max_scan_range", 100.0);
  this->declare_parameter("bbs3d.timeout_msec", 0);
  this->declare_parameter("bbs3d.use_gicp", false);

  this->declare_parameter("relocalization.manual_search_x", 10.0);
  this->declare_parameter("relocalization.manual_search_y", 10.0);
  this->declare_parameter("relocalization.manual_search_yaw_deg", 60.0);
  this->declare_parameter("relocalization.manual_initial_z", 0.0);
  this->declare_parameter("relocalization.ndt_min_confidence", 1.8);
  this->declare_parameter("relocalization.accumulate_frames", 10);
  this->declare_parameter("relocalization.gnss_has_heading", true);

  // ---- NDT / GICP fine alignment ----
  this->declare_parameter("ndt.step_size", 0.1);
  this->declare_parameter("ndt.resolution", 1.0);
  this->declare_parameter("gicp.use_gicp", true);
  this->declare_parameter("gicp.filter_range", 80.0);
  this->declare_parameter("gicp.downsample", 0.2);
  this->declare_parameter("gicp.search_radius", 0.5);
  this->declare_parameter("gicp.teps", 1e-3);
  this->declare_parameter("gicp.feps", 1e-3);
  this->declare_parameter("gicp.fitness_score", 0.3);

  this->get_parameter("scan_context.lidar_height", reloc.sc_manager->LIDAR_HEIGHT);
  this->get_parameter("scan_context.sc_dist_thres", reloc.sc_manager->SC_DIST_THRES);

  this->get_parameter("relocalization.algorithm_type", reloc.algorithm_type);
  if (reloc.algorithm_type != "bbs3d" && reloc.algorithm_type != "scan_context" && reloc.algorithm_type != "manually_set")
    throw std::invalid_argument("Unknown relocalization.algorithm_type: " + reloc.algorithm_type);
  this->get_parameter("relocalization.use_gnss", use_gnss_);
  this->get_parameter("relocalization.gnss_topic", gnss_topic_);
  {
    reloc.set_lidar_extrinsic(g_lidar_imu.t_.cast<double>(), g_lidar_imu.R_.matrix().cast<double>());
    reloc.set_extrinsic(extrinT_eigen, extrinR_eigen);
    this->get_parameter("relocalization.manual_search_x", reloc.manual_options.search_x);
    this->get_parameter("relocalization.manual_search_y", reloc.manual_options.search_y);
    this->get_parameter("relocalization.manual_search_yaw_deg", reloc.manual_options.search_yaw_deg);
    this->get_parameter("relocalization.manual_initial_z", reloc.manual_initial_z);
    this->get_parameter("relocalization.ndt_min_confidence", reloc.ndt_min_confidence);
    this->get_parameter("relocalization.accumulate_frames", reloc.accumulate_frames);
    this->get_parameter("relocalization.gnss_has_heading", gnss_has_heading_);
    if (reloc.accumulate_frames < 1 || reloc.accumulate_frames > 100)
      throw std::invalid_argument("relocalization.accumulate_frames must be in [1, 100]");

    double ndt_step = 0.1, ndt_res = 1.0;
    this->get_parameter("ndt.step_size", ndt_step);
    this->get_parameter("ndt.resolution", ndt_res);
    reloc.set_ndt_param(ndt_step, ndt_res);

    bool use_gicp = true;
    double gicp_filter_range = 80.0, gicp_ds = 0.2, gicp_search = 0.5;
    double gicp_teps = 1e-3, gicp_feps = 1e-3, gicp_fitness = 0.3;
    this->get_parameter("gicp.use_gicp", use_gicp);
    this->get_parameter("gicp.filter_range", gicp_filter_range);
    this->get_parameter("gicp.downsample", gicp_ds);
    this->get_parameter("gicp.search_radius", gicp_search);
    this->get_parameter("gicp.teps", gicp_teps);
    this->get_parameter("gicp.feps", gicp_feps);
    this->get_parameter("gicp.fitness_score", gicp_fitness);
    reloc.set_gicp_param(use_gicp, gicp_filter_range, gicp_ds, gicp_search,
                                           gicp_teps, gicp_feps, gicp_fitness);
  }

  // ---------------------------------------------------------------- 3D-BBS options
  this->get_parameter("bbs3d.voxelmap_auto_build", prior.voxelmap_auto_build);
  this->get_parameter("bbs3d.min_level_res", prior.bbs3d_option.min_level_res);
  this->get_parameter("bbs3d.max_level", prior.bbs3d_option.max_level);
  this->get_parameter("bbs3d.min_rpy", prior.bbs3d_option.min_rpy);
  this->get_parameter("bbs3d.max_rpy", prior.bbs3d_option.max_rpy);
  this->get_parameter("bbs3d.score_threshold_percentage", prior.bbs3d_option.score_threshold_percentage);
  this->get_parameter("bbs3d.num_threads", prior.bbs3d_option.num_threads);
  this->get_parameter("bbs3d.tar_leaf_size", prior.bbs3d_option.tar_leaf_size);
  this->get_parameter("bbs3d.src_leaf_size", prior.bbs3d_option.src_leaf_size);
  this->get_parameter("bbs3d.min_scan_range", prior.bbs3d_option.min_scan_range);
  this->get_parameter("bbs3d.max_scan_range", prior.bbs3d_option.max_scan_range);
  this->get_parameter("bbs3d.timeout_msec", prior.bbs3d_option.timeout_msec);
  this->get_parameter("bbs3d.use_gicp", prior.bbs3d_option.use_gicp);

  RCLCPP_WARN_STREAM(rclcpp::get_logger("superlio_localization"), YELLOW << " ---> Relocalization:"
            << " algorithm_type=" << reloc.algorithm_type
            << " map_path=" << prior.map_path
            << " use_gnss=" << (use_gnss_ ? 1 : 0)
            << " voxelmap_auto_build=" << (prior.voxelmap_auto_build ? 1 : 0)
            << " bbs3d(min_level_res=" << prior.bbs3d_option.min_level_res
            << ", max_level=" << prior.bbs3d_option.max_level
            << ", score_thres=" << prior.bbs3d_option.score_threshold_percentage
            << ", threads=" << prior.bbs3d_option.num_threads
            << ", scan_range=[" << prior.bbs3d_option.min_scan_range << ", "
            << prior.bbs3d_option.max_scan_range << "])"
            << RESET);

  print_pose_ = declare_parameter("publish.print_pose", false);
}
} // namespace LI2Sup
