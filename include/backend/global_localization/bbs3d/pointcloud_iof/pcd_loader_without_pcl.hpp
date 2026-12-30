#pragma once
#include "pcd_io.hpp"
#include <algorithm>
#include <filesystem>

namespace pciof {
template <typename T>
using Vector3 = Eigen::Matrix<T, 3, 1>;

inline bool can_convert_to_int(const std::vector<std::pair<std::string, std::string>>& name_vec) {
  for (const auto& str : name_vec) {
    try {
      std::stoi(str.second);
    } catch (const std::invalid_argument& e) {
      return false;
    } catch (const std::out_of_range& e) {
      return false;
    }
  }
  return true;
}

inline std::vector<std::pair<std::string, std::string>> load_pcd_file_paths(const std::string& folder_path) {
  std::filesystem::path dir(folder_path);
  if (!std::filesystem::exists(dir)) {
    return {};  // output error
  }

  std::vector<std::pair<std::string, std::string>> pcd_files;
  for (const auto& file : std::filesystem::directory_iterator(folder_path)) {
    const std::string extension = file.path().extension().string();
    if (extension != ".pcd" && extension != ".PCD") {
      continue;
    }
    pcd_files.emplace_back(file.path().string(), file.path().stem().string());
  }

  if (can_convert_to_int(pcd_files)) {
    std::sort(pcd_files.begin(), pcd_files.end(), [](const std::pair<std::string, std::string>& a, const std::pair<std::string, std::string>& b) {
      return std::stoi(a.second) < std::stoi(b.second);
    });
  }

  return pcd_files;
}
}  // namespace pciof
