#ifndef SUPER_LIO_RELOC_H_
#define SUPER_LIO_RELOC_H_

#include <future>
#include "backend/PriorMap.h"
#include <vector>
#include <iostream>
#include <cassert>
#include <filesystem>

#include <pcl/common/transforms.h>

#include "basic/alias.h"
#include "common/ds.h"
#include "common/timer.h"
#include "params.h"
#include "ESKF.h"
#include "OctVoxMap/OctVoxMap.hpp"
#include "OctVoxMap/VoxelGridFilter.h"
#include "ros/ROSWrapper.h"

namespace LI2Sup{

class SuperLIOReLoc{
public:
  void setROSWrapper(const ROSWrapper::Ptr& wrapper){
    data_wrapper_ = wrapper;
  }
  ~SuperLIOReLoc();
  void init();
  bool process();
  void printTimeRecord();

private:
  struct RelocTaskResult {
    bool ok = false;
    Eigen::Matrix4d imu_pose = Eigen::Matrix4d::Identity();
  };
  void resetWindow();
  void resetTracking();
  bool AcceptObservation();
  void UpdateMap();
  void Output();
  void stateWaitKFInit();
  void stateWaitMapInit();
  void stateProcess();
  bool kf_init();
  bool processFrame();
  void Propagation_Undistort();
  void DownSample();
  void Observe();
  using StateFn = void (SuperLIOReLoc::*)();
  using OctVoxMapType = OctVoxMap<BASIC::V3, BASIC::scalar>;
  using KNNHeapType = KNNHeap<5, BASIC::V3>;
  StateFn state_fn_;
  ESKF::Ptr kf_;
  OctVoxMapType::Ptr ivox_;
  VoxelGridClosest<BASIC::PointType> voxel_grid_fliter_;
  ROSWrapper::Ptr data_wrapper_;
  MeasureGroup measures_;

  std::vector<DynamicState> propagate_states_;
  BASIC::CloudPtr scan_undistort_full_;
  BASIC::CloudPtr ds_undistort_;

  bool observation_ok_ = false;
  std::size_t matched_points_ = 0;
  std::size_t effect_knn_num_ = 0;
  BASIC::VV3 points_world_v3_, points_body_v3_;
  alignas(64) bool effect_mask_[20000] = {false};
  alignas(64) bool effect_knn_mask_[20000] = {false};
  std::vector<int> effect_knn_idxs_;
  std::vector<std::array<double, 4>> abcd_vec_;

  Timer time_record_;
  PriorMap prior_;
  std::shared_ptr<LocalizationMonitor> monitor_;

  BASIC::CloudPtr init_obs_data_;
  int imu_count_ = 0, frame_count_ = 0, update_delay_ = 100;
  BASIC::V3 mean_gyro_ = BASIC::V3::Zero(), mean_acce_ = BASIC::V3::Zero();

  std::future<RelocTaskResult> reloc_future_;
  bool reloc_inflight_ = false;

};

} // namespace END.

#endif
