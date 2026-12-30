#pragma once
#include <filesystem>
#include <Eigen/Geometry>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include "utility/LogTool.h"
#include "utility/Timer.h"
#include "utility/EigenMath.h"
#include "utility/color.h"

namespace fs = std::filesystem;


/**
 * 6D位姿点云结构定义
 */
struct PointXYZIRPYT
{
    PCL_ADD_POINT4D
    PCL_ADD_INTENSITY;
    float roll;
    float pitch;
    float yaw;
    double time;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
} EIGEN_ALIGN16;

POINT_CLOUD_REGISTER_POINT_STRUCT (PointXYZIRPYT,
    (float, x, x)
    (float, y, y)
    (float, z, z)
    (float, intensity, intensity)
    (float, roll, roll)
    (float, pitch, pitch)
    (float, yaw, yaw)
    (double, time, time))

using PointType = pcl::PointXYZI;
using PointCloudType = pcl::PointCloud<PointType>;

using V3D = Eigen::Vector3d;
using M3D = Eigen::Matrix3d;
using QD = Eigen::Quaterniond;

struct GnssPose {
    double timestamp = 0;
    V3D gnss_position = V3D::Zero();
    QD gnss_quat = QD::Identity();
};
