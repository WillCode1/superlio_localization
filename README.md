# superlio_localization

从 Super-LIO 2.0 的定位模式提取的独立 ROS 2 包，使用已有点云地图进行定位。仅构建 `relocation_node`，不包含建图、回环、因子图、地图导出或后端优化。原工程中用到的基础数学代码已随包提供，无需安装 `basic` 或 `super_lio`。

## 编译

ROS 2 Humble、C++20、Eigen3、PCL（common/io/filters/registration）、TBB、OpenMP、ROS 消息、tf2_ros、pcl_conversions。使用 Livox 时需要 livox_ros_driver2；CMake 未找到该驱动时仅编译 PointCloud2 输入。先加载 ROS 2 和所需驱动环境，再在工作空间根目录执行以下纯 CPU 编译命令：

```bash
MAKEFLAGS=-j3 colcon build --packages-select superlio_localization --cmake-args -DSUPERLIO_USE_CUDA=OFF
source install/setup.bash
```

只用标准点云时可在执行 rosdep 和 colcon 前设置 `export SUPERLIO_NO_LIVOX=1`，跳过 Livox 消息依赖。切换驱动选项后重新配置（`colcon build --packages-select superlio_localization --cmake-force-configure`），启动时指定对应配置，例如 `config:=hesai.yaml`。

`SUPERLIO_USE_CUDA=OFF` 使用 CPU/OpenMP 进行 BBS3D 搜索。具备支持 C++17 的 CUDA 工具链时，将上面的选项改为 `-DSUPERLIO_USE_CUDA=ON` 编译 GPU 搜索版本，必要时按显卡指定架构（例如 RTX 5060 配合 CUDA 12.9 加 `-DCMAKE_CUDA_ARCHITECTURES=120`）。GPU 版本仍使用 CPU 为新地图生成体素索引。无需 GTSAM、glog、pcl_ros 或独立安装的 NDT/Scan Context 库。

## 启动

```bash
ros2 launch superlio_localization localization.py map_path:=/path/to/prior_map
```

- `map_path`：包含 `globalmap.pcd` 的目录。可在 `config/localization.yaml` 中设置 `official.map_path`，启动参数优先。默认不携带地图。BBS3D 缺少 `voxelmaps_coords/` 时默认会在地图目录创建索引。只读地图请提前提供索引并将 `bbs3d.voxelmap_auto_build` 设为 `false`。
- `config`：默认 `mid360s.yaml`，也可传其他传感器配置文件名或绝对路径。先加载传感器配置，再加载 `localization.yaml`。核对输入话题、点类型及外参。
- `algorithm`：默认 `bbs3d`，也支持 `manually_set` 和 `scan_context`。后者另需匹配的 `trajectory.pcd` 与 `scancontext/*.scd`。自动初始化不可用时可通过 `/initialpose` 提供初值。手动模式可加 `rviz:=true`，使用 RViz 的 2D Pose Estimate，箭头高度为 0 时使用 `relocalization.manual_initial_z`。可选 GNSS 初值使用地图系 `nav_msgs/Odometry`。
- `log_dir`：指定 `health.log` 的输出目录，默认不写文件。`rviz` 默认关闭，启用时需安装 RViz2。
- `imu_odom`：启动时覆盖 `publish.imu_odom`（默认 `true`）。设为 `imu_odom:=false` 时不创建 `/lio/imu/odom` 和 `/lio/robo/odom` 两个高频发布器，跳过对应前向预测。IMU 融合、异常检测、雷达频率的 `/lio/odom`、`/lidar_localization` 和 TF 不受影响。

## 输出与监控

保留 `/lio/odom`（IMU）、`/lidar_localization`（雷达）、`/lio/imu/odom`、`/lio/robo/odom`、TF、`/lio/path`、`/lio/global_map` 和 `/lio/cloud_world`。`/localization/status`：0 初始化、1 正常、2 传感器异常、3 定位丢失。仅 1 表示定位有效；同时检查心跳和位姿时间戳。诊断见 `/localization/diagnostics`。默认重定位后连续 10 帧通过监控才发布定位；失效后重置跟踪，保留先验地图。

派生自 Super-LIO，遵循 GPLv3。随附源码保留各组件原许可与版权声明。
