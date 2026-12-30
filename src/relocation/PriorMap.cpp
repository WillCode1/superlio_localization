#include "backend/PriorMap.h"

bool PriorMap::load()
{
    const auto root = fs::path(map_path);
    const auto globalmap_path = (root / "globalmap.pcd").string();
    const auto trajectory_path = (root / "trajectory.pcd").string();
    const auto scd_path = (root / "scancontext").string() + "/";

    if (!fs::is_regular_file(globalmap_path))
    {
        LOG_ERROR("Map file not found: %s", globalmap_path.c_str());
        return false;
    }

    Timer2 timer;
    global_map.reset(new PointCloudType());
    if (pcl::io::loadPCDFile(globalmap_path, *global_map) < 0 || global_map->empty())
    {
        LOG_ERROR("Cannot load global map: %s", globalmap_path.c_str());
        return false;
    }
    LOG_WARN("Loaded %lu map points in %.2f ms", global_map->size(), timer.elapsedLast());
    if (reloc.algorithm_type == "scan_context" &&
        (!fs::exists(trajectory_path) ||
         pcl::io::loadPCDFile(trajectory_path, *reloc.trajectory_poses) < 0 ||
         reloc.trajectory_poses->empty() || !reloc.load_keyframe_descriptor(scd_path)))
    {
        LOG_WARN("Scan Context trajectory/descriptors unavailable; waiting for /initialpose.");
        reloc.algorithm_type = "manually_set";
    }

    if (!reloc.load_prior_map(global_map))
    {
        return false;
    }


    // BBS3D hierarchical voxel map (auto-build when missing).
    // Only bbs3d needs it; scan_context / manually_set must not be blocked by it.
    if (reloc.algorithm_type == "bbs3d")
    {
        const std::string resolved_dir = map_path;
        bbs3d_option.tar_path = resolved_dir;
        const std::string voxelmap_path = resolved_dir + "/voxelmaps_coords";
        bool voxelmap_ok = true;
        if (!fs::exists(voxelmap_path))
        {
            if (voxelmap_auto_build)
            {
                LOG_WARN("voxelmaps_coords not found at %s, building it now...", voxelmap_path.c_str());
                voxelmap_ok = build_voxelmaps();
            }
            else
            {
                voxelmap_ok = false;
                LOG_ERROR("voxelmaps_coords not found at %s and voxelmap_auto_build is disabled.",
                          voxelmap_path.c_str());
            }
        }

        if (!voxelmap_ok || !reloc.bbs3d.load_config(bbs3d_option))
        {
            // Do not return false: the prior map is loaded, so /initialpose can still work.
            LOG_ERROR("BBS3D init failed (voxelmaps_coords missing or corrupted at %s), "
                      "fallback to manually_set.",
                      voxelmap_path.c_str());
            reloc.algorithm_type = "manually_set";
        }
    }

    LOG_WARN("Relocalization ready. algorithm_type = %s", reloc.algorithm_type.c_str());
    return true;
}

bool PriorMap::build_voxelmaps()
{
    std::vector<Eigen::Vector3d> tar_points;
    tar_points.reserve(global_map->size());
    for (const auto &p : global_map->points)
    {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            continue;
        tar_points.emplace_back(static_cast<double>(p.x), static_cast<double>(p.y), static_cast<double>(p.z));
    }
    if (tar_points.empty())
    {
        LOG_ERROR("build_voxelmaps: no valid points in %s", map_path.c_str());
        return false;
    }

    const double min_level_res = bbs3d_option.min_level_res;
    const int max_level = bbs3d_option.max_level;
    if (min_level_res <= 0.0 || max_level <= 0)
    {
        LOG_ERROR("build_voxelmaps: invalid bbs3d.min_level_res=%f / bbs3d.max_level=%d",
                  min_level_res, max_level);
        return false;
    }

    Timer2 timer;
    const std::string dir = map_path;
    cpu::BBS3D builder;
    builder.set_tar_points(tar_points, min_level_res, max_level);
    if (!builder.save_voxel_params(dir) || !builder.save_voxelmaps_pcd(dir))
    {
        LOG_ERROR("build_voxelmaps: save failed under %s", dir.c_str());
        return false;
    }

    LOG_WARN("build_voxelmaps done: %s/voxelmaps_coords (min_level_res=%.3f, max_level=%d, %lu points, %.1f ms).",
             dir.c_str(), min_level_res, max_level, tar_points.size(), timer.elapsedLast());
    return true;
}
