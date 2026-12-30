#pragma once
#include "backend/Relocalization.h"

class PriorMap {
public:
  bool load();
  Relocalization reloc;
  BBS3DOptions bbs3d_option{};
  bool voxelmap_auto_build = true;
  std::string map_path;
  PointCloudType::Ptr global_map;

private:
  bool build_voxelmaps();
};
