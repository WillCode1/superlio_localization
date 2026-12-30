cmake_minimum_required(VERSION 3.18)
project(superlio_localization LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
option(SUPERLIO_USE_CUDA "Use CUDA for BBS3D global search" ON)

find_package(ament_cmake REQUIRED)
set(ros_deps rclcpp std_msgs geometry_msgs nav_msgs sensor_msgs tf2_ros pcl_conversions)
foreach(dep IN LISTS ros_deps)
  find_package(${dep} REQUIRED)
endforeach()
if(NOT "$ENV{SUPERLIO_NO_LIVOX}" STREQUAL "1")
  find_package(livox_ros_driver2 QUIET)
endif()
if(livox_ros_driver2_FOUND)
  list(APPEND ros_deps livox_ros_driver2)
else()
  message(STATUS "Building for PointCloud2 sensors only (no Livox CustomMsg)")
endif()
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(PCL REQUIRED COMPONENTS common io filters registration)
find_package(TBB REQUIRED)
find_package(OpenMP REQUIRED COMPONENTS CXX)

set(global_dir include/backend/global_localization)
set(bbs_dir ${global_dir}/bbs3d)
add_executable(relocation_node
  ${bbs_dir}/cpu_bbs3d/bbs3d.cpp
  ${bbs_dir}/cpu_bbs3d/voxelmaps.cpp
  ${bbs_dir}/cpu_bbs3d/voxelmaps_io.cpp
  ${global_dir}/scancontext/Scancontext.cpp
  src/lio/Manifold.cpp
  src/lio/ESKF.cpp
  src/lio/params.cpp
  src/lio/ndt_matcher.cpp
  src/relocation/PriorMap.cpp
  src/relocation/Relocalization.cpp
  src/monitor/localization_monitor.cpp
  src/lio/tracking.cpp
  src/lio/super_lio_reloc.cpp
  src/ros/ROSWrapper.cpp
  src/apps/relocation_node.cpp
)
target_include_directories(relocation_node PRIVATE include)
ament_target_dependencies(relocation_node PUBLIC ${ros_deps})
if(livox_ros_driver2_FOUND)
  target_compile_definitions(relocation_node PRIVATE SUPERLIO_HAS_LIVOX)
endif()
target_link_libraries(relocation_node PRIVATE Eigen3::Eigen TBB::tbb OpenMP::OpenMP_CXX
  pcl_common pcl_io pcl_filters pcl_registration)

if(SUPERLIO_USE_CUDA)
  enable_language(CUDA)
  find_package(CUDAToolkit REQUIRED)
  set(gpu_dir ${bbs_dir}/gpu_bbs3d)
  add_library(bbs3d_cuda STATIC
    ${gpu_dir}/bbs3d.cu ${gpu_dir}/calc_score.cu ${gpu_dir}/voxelmaps.cu
    ${gpu_dir}/stream_manager/check_error.cu ${gpu_dir}/voxelmaps_io.cu)
  set_target_properties(bbs3d_cuda PROPERTIES CUDA_STANDARD 17 CUDA_STANDARD_REQUIRED ON)
  target_compile_options(bbs3d_cuda PRIVATE $<$<CUDA_COMPILER_ID:NVIDIA>:--expt-relaxed-constexpr>)
  target_link_libraries(bbs3d_cuda PUBLIC Eigen3::Eigen CUDA::cudart)
  target_compile_definitions(bbs3d_cuda PUBLIC USE_CUDA)
  target_link_libraries(relocation_node PRIVATE bbs3d_cuda)
endif()

install(TARGETS relocation_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE README.md DESTINATION share/${PROJECT_NAME})
ament_package()
