#pragma once
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl/registration/ndt.h>
#include <pcl/registration/gicp.h>
#include "backend/Header.h"
#include <pcl/common/distances.h>
#include <mutex>
#include <stdexcept>
#include "backend/global_localization/ndt_matcher.h"
#include "backend/global_localization/bbs3d/bbs3d.h"
#include "backend/global_localization/scancontext/Scancontext.h"


class Relocalization
{
public:
    Relocalization();
    ~Relocalization();
    void set_extrinsic(const V3D &transl, const M3D &rot);
    bool load_prior_map(const PointCloudType::Ptr &global_map);
    bool load_keyframe_descriptor(const std::string &path);
    bool run(const PointCloudType::Ptr &scan, Eigen::Matrix4d &result, const double &lidar_beg_time);

    // The ROS callback only replaces the pending request. The owner applies it
    // between searches, never modifying the seed in use by the worker.
    void request_manual_pose(const V3D &position, double lidar_yaw);
    bool apply_pending_manual_pose(bool prefer_manual);
    bool has_manual_pose() const { return prior_pose_inited; }
    bool has_recent_gnss(double stamp);
    int accumulate_frames = 10;
    void set_lidar_extrinsic(const V3D &transl, const M3D &rot)
    {
        imu_from_lidar.topLeftCorner<3, 3>() = rot;
        imu_from_lidar.topRightCorner<3, 1>() = transl;
    }
    void set_gnss_pose(const GnssPose &pose, bool has_heading)
    {
        std::lock_guard<std::mutex> lock(gnss_mutex);
        have_gnss = std::isfinite(pose.timestamp) && pose.gnss_position.allFinite() &&
                    pose.gnss_quat.coeffs().allFinite() && pose.gnss_quat.norm() > 1e-8;
        if (!have_gnss) return;
        gnss_pose.timestamp = pose.timestamp;
        gnss_pose.gnss_position = pose.gnss_position;
        gnss_pose.gnss_quat = pose.gnss_quat.normalized();
        gnss_has_heading = has_heading;
    }
    void clear_gnss_pose()
    {
        std::lock_guard<std::mutex> lock(gnss_mutex);
        have_gnss = false;
    }
    void set_ndt_param(const double &_step_size, const double &_resolution);
    void set_gicp_param(bool _use_gicp, const double &filter_range, const double &gicp_ds, const double &search_radi, const double &tep, const double &fep, const double &fit_score);

    std::string algorithm_type = "UNKNOW";
    NdtMatcher::Options manual_options;
    double manual_initial_z = 0.0;
    double ndt_min_confidence = NdtMatcher::kDefaultMinConfidence;
    void update_imu_tilt(const V3D &rpy)
    {
        imu_tilt = rpy.head<2>();
        have_imu_tilt = imu_tilt.allFinite();
    }
    BBS3D bbs3d;

    pcl::PointCloud<PointXYZIRPYT>::Ptr trajectory_poses;
    std::shared_ptr<ScanContext::SCManager> sc_manager; // scan context

private:
    bool refine_bbs3d(const PointCloudType::Ptr &scan, Eigen::Matrix4d &result);
    bool run_bbs3d(const PointCloudType::Ptr &scan, Eigen::Matrix4d &result);
    bool run_scan_context(const PointCloudType::Ptr &scan, Eigen::Matrix4d &result);
    bool run_gnss_relocalization(const PointCloudType::Ptr &scan, Eigen::Matrix4d &result, double time);
    bool run_manually_set(const PointCloudType::Ptr &scan, Eigen::Matrix4d &result);
    bool match_seed(const char *source, const PointCloudType::Ptr &scan, const Eigen::Matrix4d &seed,
                    const NdtMatcher::Options &options, Eigen::Matrix4d &result);

    std::mutex gnss_mutex;
    GnssPose gnss_pose;
    bool have_gnss = false, gnss_has_heading = false;
    Eigen::Matrix4d extrinsic_imu2gnss;
    Eigen::Matrix4d imu_from_lidar = Eigen::Matrix4d::Identity();
    std::mutex pending_mutex;
    V3D pending_position = V3D::Zero();
    double pending_yaw = 0.;
    bool pending = false, prefer_manual = false;
    V3D manual_position = V3D::Zero();
    Eigen::Vector2d imu_tilt = Eigen::Vector2d::Zero();
    bool have_imu_tilt = false;
    double manual_yaw = 0;
    bool prior_pose_inited = false;
    std::unique_ptr<NdtMatcher> matcher;

    // Only BBS3D uses the original PCL refinement.
    double step_size = 0.1;
    double resolution = 1;

    // gicp
    bool use_gicp = true;
    double filter_range = 80;
    double gicp_downsample = 0.2;
    double search_radius = 0.2;
    double teps = 0.001;
    double feps = 0.001;
    double fitness_score = 0.3;

    pcl::VoxelGrid<PointType> voxel_filter;
    pcl::NormalDistributionsTransform<PointType, PointType> ndt;
    pcl::GeneralizedIterativeClosestPoint<PointType, PointType> gicp;
};
