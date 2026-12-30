#include "backend/Relocalization.h"
#include <pcl/common/transforms.h>

Relocalization::Relocalization()
{
    sc_manager = std::make_shared<ScanContext::SCManager>();
    trajectory_poses.reset(new pcl::PointCloud<PointXYZIRPYT>());
    extrinsic_imu2gnss.setIdentity();
}

Relocalization::~Relocalization()
{
}

void Relocalization::set_extrinsic(const V3D &transl, const M3D &rot)
{
  extrinsic_imu2gnss.setIdentity();
  extrinsic_imu2gnss.topLeftCorner(3, 3) = rot;
  extrinsic_imu2gnss.topRightCorner(3, 1) = transl;
}

bool Relocalization::match_seed(const char *source, const PointCloudType::Ptr &scan,
                                 const Eigen::Matrix4d &seed, const NdtMatcher::Options &options,
                                 Eigen::Matrix4d &result)
{
    if (!matcher || !scan || scan->empty() || !seed.allFinite())
        return false;
    Timer2 timer;
    const auto match = matcher->match(*scan, imu_from_lidar, seed, options);
    LOG_WARN("NDT %s: candidates=%d trials=%d confidence=%.4f accepted=%d time=%.2f ms",
             source, match.candidates, match.trials, match.confidence, int(match.accepted), timer.elapsedLast());
    if (!match.accepted)
        return false;

    result = match.pose;
    V3D pos, rpy;
    EigenMath::DecomposeAffineMatrix(result, pos, rpy);
    LOG_WARN("NDT pose = (%.3f,%.3f,%.3f,%.3f,%.3f,%.3f)", pos.x(), pos.y(), pos.z(),
             RAD2DEG(rpy.x()), RAD2DEG(rpy.y()), RAD2DEG(rpy.z()));
    return true;
}

bool Relocalization::run_gnss_relocalization(const PointCloudType::Ptr &scan, Eigen::Matrix4d &result, double time)
{
    Eigen::Matrix4d seed = Eigen::Matrix4d::Identity();
    bool has_heading;
    {
        std::lock_guard<std::mutex> lock(gnss_mutex);
        if (!have_gnss || !(std::abs(time - gnss_pose.timestamp) <= 0.5))
            return false;
        seed.topLeftCorner<3, 3>() = gnss_pose.gnss_quat.toRotationMatrix();
        seed.topRightCorner<3, 1>() = gnss_pose.gnss_position;
        has_heading = gnss_has_heading;
    }
    seed *= extrinsic_imu2gnss;
    if (!has_heading)
    {
        // NavSatFix supplies no attitude. Use gravity for tilt and search a full turn.
        seed.topLeftCorner<3, 3>() = EigenMath::RPY2Quaternion(V3D(imu_tilt.x(), imu_tilt.y(), 0)).toRotationMatrix();
    }
    return match_seed("gnss", scan, seed, {2., 2., has_heading ? 6. : 180.}, result);
}

bool Relocalization::run_bbs3d(const PointCloudType::Ptr &scan, Eigen::Matrix4d &result)
{
    Eigen::Matrix4d rough_mat;
    pcl::PointCloud<pcl::PointXYZ>::Ptr bbs_input(new pcl::PointCloud<pcl::PointXYZ>());

    pcl::PointXYZ tmp;
    for (auto &point : scan->points)
    {
        auto norm = pcl::euclideanDistance(point, pcl::PointXYZ(0, 0, 0));
        if (norm < bbs3d.min_scan_range || norm > bbs3d.max_scan_range)
          continue;
        tmp.x = point.x;
        tmp.y = point.y;
        tmp.z = point.z;
        bbs_input->push_back(tmp);
    }

    if (bbs_input->empty()) return false;
    if (bbs3d.src_leaf_size != 0.0f)
    {
        pcl::VoxelGrid<pcl::PointXYZ> filter;
        filter.setLeafSize(bbs3d.src_leaf_size, bbs3d.src_leaf_size, bbs3d.src_leaf_size);
        filter.setInputCloud(bbs_input);
        filter.filter(*bbs_input);
    }

    if (bbs_input->empty() || !bbs3d.run(bbs_input, rough_mat))
    {
        LOG_ERROR("bbs3d failed! Please move the vehicle to another position and try again.");
        return false;
    }

    // BBS3D returns T_map_lidar; only the final result is converted to T_map_imu.
    LOG_WARN("bbs3d success! refining lidar pose");
    result = rough_mat;
    return refine_bbs3d(scan, result);
}

bool Relocalization::run_scan_context(const PointCloudType::Ptr &scan, Eigen::Matrix4d &result)
{
    // Super-LIO records both keyframe scans and trajectory poses in the IMU frame.
    PointCloudType::Ptr body(new PointCloudType());
    pcl::transformPointCloud(*scan, *body, imu_from_lidar.cast<float>());
    PointCloudType scan_ds;
    voxel_filter.setLeafSize(0.5, 0.5, 0.5);
    voxel_filter.setInputCloud(body);
    voxel_filter.filter(scan_ds);
    auto sc_res = sc_manager->relocalize(scan_ds);
    if (sc_res.first < 0 || static_cast<size_t>(sc_res.first) >= trajectory_poses->size())
    {
        LOG_WARN("No Scan Context candidate: index=%d", sc_res.first);
        return false;
    }
    const auto &p = trajectory_poses->points[sc_res.first];
    const Eigen::Matrix4d map_from_imu = EigenMath::CreateAffineMatrix(
        V3D(p.x, p.y, p.z), V3D(p.roll, p.pitch, p.yaw + sc_res.second));
    return match_seed("scan_context", scan, map_from_imu,
                      {2., 2., 6.}, result);
}

bool Relocalization::run_manually_set(const PointCloudType::Ptr &scan, Eigen::Matrix4d &result)
{
    if (!have_imu_tilt)
    {
        LOG_WARN("Waiting for IMU gravity alignment before manual localization.");
        return false;
    }

    // R_I_L maps LiDAR vectors into the IMU frame. Gravity fixes the LiDAR
    // roll/pitch, but its heading must come from the RViz arrow.
    const M3D level_from_imu = EigenMath::RPY2RotationMatrix(V3D(imu_tilt.x(), imu_tilt.y(), 0.));
    const M3D level_from_lidar = level_from_imu * imu_from_lidar.topLeftCorner<3, 3>();
    const V3D lidar_rpy = EigenMath::RotationMatrix2RPY(level_from_lidar);
    // Rotate about map Z to replace only LiDAR yaw. NDT expects T_map_imu
    // and applies T_imu_lidar to the scan, including its translation, once.
    Eigen::Matrix4d seed = Eigen::Matrix4d::Identity();
    seed.topLeftCorner<3, 3>() = Eigen::AngleAxisd(manual_yaw - lidar_rpy.z(), V3D::UnitZ()) * level_from_imu;
    seed.topRightCorner<3, 1>() = manual_position;
    LOG_INFO("Manual LiDAR seed RPY (deg) = (%.6f,%.6f,%.6f)",
             RAD2DEG(lidar_rpy.x()), RAD2DEG(lidar_rpy.y()), RAD2DEG(manual_yaw));
    if (!match_seed("manual", scan, seed, manual_options, result))
        return false;
    return true;
}

bool Relocalization::run(const PointCloudType::Ptr &scan, Eigen::Matrix4d &result, const double &lidar_beg_time)
{
    if (!scan || scan->empty()) return false;
    const bool manual_request = (prefer_manual || algorithm_type == "manually_set") && prior_pose_inited;
    bool success = !manual_request && run_gnss_relocalization(scan, result, lidar_beg_time);
    if (!manual_request && !success && algorithm_type == "bbs3d")
        success = run_bbs3d(scan, result);
    if (!manual_request && !success && algorithm_type == "scan_context")
        success = run_scan_context(scan, result);
    if (!success && prior_pose_inited)
        success = run_manually_set(scan, result);
    if (!success)
    {
        LOG_ERROR("relocalization failed!");
        return false;
    }
    // Only the priority override is one-shot. Keep the seed until the next /initialpose.
    prefer_manual = false;
    LOG_WARN("relocalization successfully!");
    return true;
}

bool Relocalization::load_keyframe_descriptor(const std::string &path)
{
    if (!fs::is_directory(path))
        return false;

    size_t count = 0, num_digits = 0;
    for (const auto &entry : fs::directory_iterator(path)) {
        if (entry.is_regular_file() && entry.path().extension() == ".scd") {
            ++count;
            num_digits = entry.path().stem().string().size();
        }
    }
    if (count < 10 || count != trajectory_poses->size()) return false;
    return sc_manager->loadPriorSCD(path, num_digits, trajectory_poses->size());
}

bool Relocalization::load_prior_map(const PointCloudType::Ptr &global_map)
{
    try
    {
        manual_options.validate();
        if (!std::isfinite(manual_initial_z))
            throw std::invalid_argument("Invalid manual initial height");
        matcher = std::make_unique<NdtMatcher>(*global_map, ndt_min_confidence);
    }
    catch (const std::invalid_argument &e)
    {
        LOG_ERROR("Invalid localization parameters: %s", e.what());
        return false;
    }
    LOG_INFO("NDT manual: X +/-%.2f m, Y +/-%.2f m, yaw +/-%.2f deg, Z=%.2f m, shared confidence > %.2f",
             manual_options.search_x, manual_options.search_y, manual_options.search_yaw_deg,
             manual_initial_z, ndt_min_confidence);
    if (algorithm_type != "bbs3d") return true;

    ndt.setInputTarget(global_map);
    ndt.setMaximumIterations(150);
    ndt.setTransformationEpsilon(teps);
    ndt.setStepSize(step_size);
    ndt.setResolution(resolution);

    if (use_gicp)
    {
        gicp.setInputTarget(global_map);
        gicp.setMaximumIterations(150);
        gicp.setMaxCorrespondenceDistance(search_radius);
        gicp.setTransformationEpsilon(teps);
        gicp.setEuclideanFitnessEpsilon(feps);
    }
    return true;
}

bool Relocalization::refine_bbs3d(const PointCloudType::Ptr &scan, Eigen::Matrix4d &result)
{
    Timer2 timer;
    PointCloudType::Ptr filter(new PointCloudType());
    for (auto &point : scan->points)
        if (point.getVector3fMap().squaredNorm() < filter_range * filter_range)
            filter->push_back(point);

    if (filter->empty()) return false;
    voxel_filter.setLeafSize(gicp_downsample, gicp_downsample, gicp_downsample);
    voxel_filter.setInputCloud(filter);
    voxel_filter.filter(*filter);

    PointCloudType::Ptr aligned(new PointCloudType());
    ndt.setInputSource(filter);
    ndt.align(*aligned, result.cast<float>());

    if (!ndt.hasConverged() || !ndt.getFinalTransformation().allFinite())
    {
        LOG_ERROR("NDT not converge!");
        return false;
    }
    else if (ndt.getFitnessScore() > fitness_score)
    {
        LOG_ERROR("failed! NDT fitness_score = %f.", ndt.getFitnessScore());
        return false;
    }
    if (ndt.getFitnessScore() < 0.1)
    {
        LOG_WARN("NDT fitness_score = %f.", ndt.getFitnessScore());
    }
    else
    {
        LOG_ERROR("NDT fitness_score = %f.", ndt.getFitnessScore());
    }

    result = ndt.getFinalTransformation().cast<double>();
    result *= imu_from_lidar.inverse();

    Eigen::Vector3d pos, euler;
    EigenMath::DecomposeAffineMatrix(result, pos, euler);
    LOG_WARN("ndt pose = (%.2lf,%.2lf,%.2lf,%.2lf,%.2lf,%.2lf), ndt_time = %.2lf ms, ndt_iters = %d",
             pos(0), pos(1), pos(2), RAD2DEG(euler(0)), RAD2DEG(euler(1)), RAD2DEG(euler(2)), timer.elapsedLast(), ndt.getFinalNumIteration());

    if (use_gicp)
    {
        gicp.setInputSource(filter);
        gicp.align(*aligned, ndt.getFinalTransformation());

        if (!gicp.hasConverged() || !gicp.getFinalTransformation().allFinite())
        {
            LOG_ERROR("GICP not converge!");
            return false;
        }
        else if (gicp.getFitnessScore() > fitness_score)
        {
            LOG_ERROR("failed! GICP fitness_score = %f.", gicp.getFitnessScore());
            return false;
        }
        if (gicp.getFitnessScore() < 0.1)
        {
            LOG_WARN("GICP fitness_score = %f.", gicp.getFitnessScore());
        }
        else
        {
            LOG_ERROR("GICP fitness_score = %f.", gicp.getFitnessScore());
        }

        result = gicp.getFinalTransformation().cast<double>();
        result *= imu_from_lidar.inverse();

        EigenMath::DecomposeAffineMatrix(result, pos, euler);
        LOG_WARN("gicp pose = (%.2lf,%.2lf,%.2lf,%.2lf,%.2lf,%.2lf), gicp_time = %.2lf ms",
                 pos(0), pos(1), pos(2), RAD2DEG(euler(0)), RAD2DEG(euler(1)), RAD2DEG(euler(2)), timer.elapsedLast());
    }
    return true;
}

bool Relocalization::has_recent_gnss(double stamp)
{
    std::lock_guard<std::mutex> lock(gnss_mutex);
    return have_gnss && std::abs(stamp - gnss_pose.timestamp) <= 0.5;
}

void Relocalization::request_manual_pose(const V3D &position, double lidar_yaw)
{
    if (!position.allFinite() || !std::isfinite(lidar_yaw)) return;
    std::lock_guard<std::mutex> lock(pending_mutex);
    pending_position = position;
    pending_yaw = lidar_yaw;
    pending = true;
}

bool Relocalization::apply_pending_manual_pose(bool priority)
{
    std::lock_guard<std::mutex> lock(pending_mutex);
    if (!pending) return false;
    pending = false;
    prefer_manual = priority || prefer_manual;
    manual_position = pending_position;
    if (manual_position.z() == 0.0) manual_position.z() = manual_initial_z;
    manual_yaw = pending_yaw;
    LOG_WARN("set_init_pose = (%.2lf,%.2lf,%.2lf), LiDAR yaw = %.2lf deg", manual_position.x(),
             manual_position.y(), manual_position.z(), RAD2DEG(manual_yaw));
    prior_pose_inited = true;
    return true;
}

void Relocalization::set_ndt_param(const double &_step_size, const double &_resolution)
{
    step_size = _step_size;
    resolution = _resolution;
}

void Relocalization::set_gicp_param(bool _use_gicp, const double &_filter_range, const double &gicp_ds, const double &search_radi, const double &tep, const double &fep, const double &fit_score)
{
    use_gicp = _use_gicp;
    filter_range = _filter_range;
    gicp_downsample = gicp_ds;
    search_radius = search_radi;
    teps = tep;
    feps = fep;
    fitness_score = fit_score;
}
