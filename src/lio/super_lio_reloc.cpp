#include "lio/super_lio_reloc.h"
#include "monitor/localization_monitor.h"

#include <chrono>
#include <cmath>

using namespace BASIC;

namespace LI2Sup{

SuperLIOReLoc::~SuperLIOReLoc() {
  if (reloc_future_.valid()) reloc_future_.wait();
}

void SuperLIOReLoc::init(){
  ivox_.reset(new OctVoxMapType(OctVoxMapType::Options{g_ivox_resolution, g_ivox_capacity}));
  kf_.reset(new ESKF());
  data_wrapper_->setESKF(kf_);

  data_wrapper_->load_localization_params(prior_);
  scan_undistort_full_.reset(new PointCloudType());
  ds_undistort_.reset(new PointCloudType());
  init_obs_data_.reset(new PointCloudType());

  points_world_v3_.reserve(21000);
  abcd_vec_.resize(20000);
  effect_knn_idxs_.resize(20000);
  voxel_grid_fliter_.setLeafSize(g_voxel_fliter_size);

  RCLCPP_INFO_STREAM(rclcpp::get_logger("superlio_localization"), GREEN << " ---> [SuperLIO]: initialized." << RESET);

  if (!prior_.load())
    throw std::runtime_error("Cannot initialize localization prior map");

  // Both initialization and tracking must use the same map, even after a reset.
  const auto &prior = prior_.global_map;
  VV3 map_v3;
  map_v3.reserve(prior->size());
  for (const auto &p : *prior)
    if (p.getVector3fMap().allFinite()) map_v3.emplace_back(p.x, p.y, p.z);
  ivox_->insert(map_v3, true);
  data_wrapper_->set_global_map(prior);
  monitor_ = std::make_shared<LocalizationMonitor>(*data_wrapper_);
  data_wrapper_->setMonitor(monitor_);
  data_wrapper_->set_initial_data(prior_.reloc);
  data_wrapper_->set_gnss_data(prior_.reloc);
  state_fn_ = &SuperLIOReLoc::stateWaitKFInit;
  RCLCPP_INFO_STREAM(rclcpp::get_logger("superlio_localization"), "Localization map ready: " << prior->size());
}

void SuperLIOReLoc::resetWindow() {
  imu_count_ = frame_count_ = 0;
  mean_gyro_.setZero();
  mean_acce_.setZero();
  init_obs_data_->clear();
}

void SuperLIOReLoc::resetTracking() {
  // Replacing the filter clears both prediction clocks, covariance, biases,
  // velocities and previous IMU samples. Leave the prior map and matchers intact.
  kf_ = std::make_shared<ESKF>();
  data_wrapper_->setESKF(kf_);
  data_wrapper_->clear();
  prior_.reloc.clear_gnss_pose();
  measures_ = MeasureGroup{};
  propagate_states_.clear();
  scan_undistort_full_->clear();
  ds_undistort_->clear();
  points_body_v3_.clear();
  points_world_v3_.clear();
  effect_knn_num_ = 0;
  monitor_->resetTracking();
  update_delay_ = 100;
  resetWindow();
  state_fn_ = &SuperLIOReLoc::stateWaitKFInit;
}

bool SuperLIOReLoc::AcceptObservation() {
  // Last IMU propagation state is the prior, before the point-to-plane update.
  const auto* prior = propagate_states_.empty() ? nullptr : &propagate_states_.back();
  if (!monitor_->observe(*kf_, prior, observation_ok_, matched_points_, ds_undistort_->size(),
                         !measures_.imu.empty())) {
    resetTracking();
    return false;
  }
  return true;
}

bool SuperLIOReLoc::process() {
  // The wall timer runs even when one sensor disappears and no frame can be formed.
  monitor_->poll(reloc_inflight_);
  if (monitor_->state() == LocalizationMonitor::State::SensorError) {
    // Do not reset shared backend state while the worker is using it, or apply a stale pose.
    if (reloc_inflight_) {
      if (reloc_future_.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready)
        return false;
      reloc_future_.get();
      reloc_inflight_ = false;
    }
    if (monitor_->takeSensorReset()) resetTracking();
    else if (monitor_->takeClockReset()) data_wrapper_->clear();
    data_wrapper_->sync_measure(measures_);  // recovery samples only, never feed a stale window
    return false;
  }
  if (reloc_inflight_) {
    (this->*state_fn_)();
    return false;
  }
  const bool tracking = state_fn_ != &SuperLIOReLoc::stateWaitKFInit;
  if (prior_.reloc.apply_pending_manual_pose(tracking)) {
    monitor_->initializing("manual_pose");
    if (tracking) resetTracking();
    else resetWindow();
  }
  return processFrame();
}

bool SuperLIOReLoc::kf_init() {
  auto &reloc = prior_.reloc;
  if (reloc_inflight_) {
    if (reloc_future_.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready)
      return false;
    const RelocTaskResult result = reloc_future_.get();
    reloc_inflight_ = false;
    data_wrapper_->clear();  // discard samples received during the search
    if (reloc.apply_pending_manual_pose(true)) {
      RCLCPP_WARN_STREAM(rclcpp::get_logger("superlio_localization"), "New manual pose: discarding the background result");
      resetWindow();
      return false;
    }
    if (!result.ok || !result.imu_pose.allFinite()) {
      RCLCPP_WARN_STREAM(rclcpp::get_logger("superlio_localization"), "Relocalization failed, waiting for a fresh window");
      resetWindow();
      return false;
    }

    ESKF::Options options;
    options.gyro_var_ = g_imu_ng;
    options.acce_var_ = g_imu_na;
    options.bias_gyro_var_ = g_imu_nbg;
    options.bias_acce_var_ = g_imu_nba;
    options.num_iterations_ = g_kf_max_iterations;
    options.quit_eps_ = g_kf_quit_eps;
    kf_->SetInitialConditions(options, mean_gyro_, V3::Zero(), g_gravity_norm / mean_acce_.norm(),
                              V3(0, 0, -g_gravity_norm));
    auto state = kf_->GetSysState();
    state.R = SO3(result.imu_pose.block<3, 3>(0, 0).cast<scalar>());
    state.p = result.imu_pose.block<3, 1>(0, 3).cast<scalar>();
    state.v.setZero();
    state.timestamp = -1.;
    kf_->SetX(state);
    resetWindow();
    RCLCPP_INFO_STREAM(rclcpp::get_logger("superlio_localization"), "Relocalization success, imu_pose:\n" << result.imu_pose);
    return true;
  }

  const double lidar_time = measures_.lidar.end_time;
  if (reloc.algorithm_type == "manually_set" && !reloc.has_manual_pose() &&
      !reloc.has_recent_gnss(lidar_time)) {
    if (frame_count_) resetWindow();
    return false;
  }
  if (!measures_.lidar.pc || measures_.lidar.pc->empty() || measures_.imu.empty()) return false;
  for (const auto &imu : measures_.imu) {
    ++imu_count_;
    mean_gyro_ += (imu.gyr - mean_gyro_) / imu_count_;
    mean_acce_ += (imu.acc - mean_acce_) / imu_count_;
  }
  for (const auto &p : *measures_.lidar.pc)
    init_obs_data_->emplace_back(p.x, p.y, p.z, p.intensity);
  if (++frame_count_ < reloc.accumulate_frames) return false;
  if (!imu_count_ || !(mean_acce_.norm() > 1e-6) || !mean_acce_.allFinite() || !mean_gyro_.allFinite()) {
    resetWindow();
    return false;
  }

  const M3 aligned = Quat::FromTwoVectors(mean_acce_.normalized(), V3::UnitZ()).toRotationMatrix();
  const scalar yaw = std::atan2(aligned(1, 0), aligned(0, 0));
  const M3 rot = Eigen::AngleAxis<scalar>(-yaw, V3::UnitZ()) * aligned;
  reloc.update_imu_tilt(EigenMath::RotationMatrix2RPY(M3D(rot.cast<double>())));
  if (reloc.algorithm_type == "bbs3d") {
    const M3D lidar_rot = (rot * g_lidar_imu.R_.matrix()).cast<double>();
    const V3D rpy = EigenMath::RotationMatrix2RPY(lidar_rot);
    reloc.bbs3d.reset_rpy(V3D(rpy.x(), rpy.y(), 0.));
  }

  // The worker owns this cloud. No callbacks touch its pose seed or IMU means.
  CloudPtr scan(new PointCloudType());
  scan.swap(init_obs_data_);
  RCLCPP_INFO_STREAM(rclcpp::get_logger("superlio_localization"), "RELOC start frames=" << frame_count_ << " points=" << scan->size());
  try {
    reloc_future_ = std::async(std::launch::async, [this, scan, lidar_time]() {
      RelocTaskResult r;
      try {
        r.ok = prior_.reloc.run(scan, r.imu_pose, lidar_time);
      } catch (const std::exception &e) {
        RCLCPP_ERROR_STREAM(rclcpp::get_logger("superlio_localization"), "Relocalization worker: " << e.what());
      }
      return r;
    });
    reloc_inflight_ = true;
  } catch (const std::exception &e) {
    RCLCPP_ERROR_STREAM(rclcpp::get_logger("superlio_localization"), "Cannot start relocalization: " << e.what());
    resetWindow();
  }
  return false;
}

void SuperLIOReLoc::UpdateMap() {
  if(!g_update_map) return;

  if(update_delay_ > 0){
    update_delay_--;
    std::cout << "Update map Delay: " << 100 - update_delay_ << " %" << std::endl;
    return;
  }

  const size_t ptsize = ds_undistort_->size();
  if (ptsize == 0 || ptsize > std::size(effect_mask_) || kf_->GetTime() < 0) return;

  const auto last_pose_ = kf_->GetSE3();
  points_world_v3_.resize(ptsize);

  const auto R = last_pose_.R_;
  const auto t = last_pose_.t_;

  for (size_t i = 0; i < ptsize; ++i) {
    const auto& pt = points_body_v3_[i];
    points_world_v3_[i] = R * pt + t;
  }

  ivox_->insert(points_world_v3_);

}


void SuperLIOReLoc::Output() {
  if (monitor_->state() != LocalizationMonitor::State::Normal) return;
  auto state = kf_->GetNavState();
  data_wrapper_->pub_odom(state);

  Eigen::Matrix4f transformation = Eigen::Matrix4f::Identity();
  transformation.block<3, 3>(0, 0) = state.R.R_.cast<float>();
  transformation.block<3, 1>(0, 3) = state.p.cast<float>();

  CloudPtr world_pc(new PointCloudType());

  if(g_visual_map){
    static int count = -1;
    count++;
    if(count % g_pub_step != 0){
      return;
    }
    count = 0;
    if(g_visual_dense){
      pcl::transformPointCloud(*scan_undistort_full_, *world_pc, transformation);
      data_wrapper_->pub_cloud_world(world_pc, state.timestamp);
    }else{
      pcl::transformPointCloud(*ds_undistort_, *world_pc, transformation);
      data_wrapper_->pub_cloud_world(world_pc, state.timestamp);
    }
  }

}



} // namespace END.
