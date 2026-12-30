# BA-LINS · LiDAR–Inertial Navigation

本项目基于改进版 FF-LINS，复现 BA-LINS 的多关键帧共面关联、平面厚度残差和自适应协方差。两种算法共用 IMU 预积分、滑动窗口边缘化先验和在线外参及时延标定。[论文](https://arxiv.org/abs/2401.11491) · [复现报告](results/hku_main_building.md) · [实验数据](results/hku_main_building.csv)

**Unofficial reproduction** based on [Wyp20/LIO](https://github.com/Wyp20/LIO). The original authors maintain [FF-LINS](https://github.com/i2Nav-WHU/FF-LINS). This repository uses the ROS package name `ff_lins` and retains the `ff_lins/` source tree.

## LIO 集成

本仓库作为 [LIO](https://github.com/Wyp20/LIO) 的 `src/FF-LINS` 子模块，默认编译 PointCloud2 输入。下方 R3LIVE 实验需要开启 `FF_LINS_WITH_LIVOX`。点云、CSV 和复现报告对应历史版本 [284c75c](https://github.com/Wyp20/BA-LINS-reimpl/tree/284c75c)。复用报告中的命令时，将 ROS 包名 `ba_lins` 改为 `ff_lins`，保留 launch 文件名。

## 点云对比 · R3LIVE hku_main_building

![FF-LINS 与 BA-LINS 全包地图俯视图，以及起点附近首尾 25 秒的点云竖直剖面](results/hku_pointclouds.png)

**上图**为同一完整 rosbag 的俯视图。颜色表示相对高度，亮度表示点密度。**下图**为起点附近的竖直剖面，青色和橙色分别表示已导出关键帧的最初和最后 25 秒，重叠区域呈浅色。观察下方的长水平面，可以看到 BA-LINS 首尾两次扫描的高度差较小。

两列使用相同的坐标范围、比例尺和色标。剖面取世界系 `|y| ≤ 2 m`，横轴为 x，纵轴为 −z。点云按各自估计的关键帧位姿投影，未做二次配准或闭环校正。[绘图脚本](scripts/compare_maps.py)

| 算法 | 论文表 II | 本仓库首尾位置误差 | 配置 |
| --- | ---: | ---: | --- |
| FF-LINS | 1.20 m | 1.030 m | [双帧点到平面](config/ff_lins_r3live.yaml) |
| BA-LINS | 0.65 m | **0.592 m** | [多帧平面厚度](config/ba_lins_r3live.yaml) |

BA-LINS 三次完整运行的误差均为 0.591892 m，关闭点云保存时平均耗时 238.18 s，数据时长约 1170 s。该序列返回起点，评估取原始轨迹首尾三维位置差的范数。全程位姿真值缺失，因此该指标只反映首尾漂移。点云图来自另一次开启地图保存的全包对照，两组误差与表中结果一致。

## 编译 · Build

验证环境为 Ubuntu 20.04、ROS Noetic、C++17 和 Ceres 2.2.0。先安装 ROS Noetic、Ceres ≥ 2.1 和 [livox_ros_driver](https://github.com/Livox-SDK/livox_ros_driver)。以下命令假设驱动工作区为 `~/ws_livox`，Ceres 安装在 `~/.local`。

```bash
sudo apt install libeigen3-dev libgoogle-glog-dev libtbb-dev libyaml-cpp-dev libpcl-dev
mkdir -p ~/BA-LINS_ws/src
cd ~/BA-LINS_ws/src
git clone https://github.com/Wyp20/BA-LINS-reimpl.git BA-LINS
cd ~/BA-LINS_ws
source /opt/ros/noetic/setup.bash
source ~/ws_livox/devel/setup.bash
catkin_make -j4 -DFF_LINS_WITH_LIVOX=ON -DCMAKE_BUILD_TYPE=Release -DCeres_DIR="$HOME/.local/lib/cmake/Ceres"
```

## 离线运行 · Run

从 [R3LIVE 数据集](https://github.com/ziv-lin/r3live_dataset) 获取 `hku_main_building.bag`。输入话题为 `/livox/imu` 和 `/livox/lidar`。按本机路径修改 `bag` 和两个 YAML 中的 `outputpath`，确保输出目录的父目录已存在。

```bash
source ~/BA-LINS_ws/devel/setup.bash
export LD_LIBRARY_PATH="$HOME/.local/lib:$LD_LIBRARY_PATH"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2 TBB_NUM_THREADS=2
bag=/data/r3live/hku_main_building/hku_main_building.bag

roslaunch ff_lins ff_lins_read.launch bagfile:="$bag"
roslaunch ff_lins ba_lins_read.launch bagfile:="$bag"
```

两个入口共用 `ff_lins_ros`，分别加载 FF 与 BA 配置。可用 `configfile:=/absolute/path/to/config.yaml` 覆盖默认值。在线订阅使用 `ff_lins_play.launch` 或 `ba_lins_play.launch`。

每次运行在 `outputpath/T时间戳/` 下生成 `trajectory.csv`（空白分隔，列为 `t x y z qx qy qz qw`）、`lidar_extrinsic.txt`、`lidar_statistic.txt` 和 `LINS_IMU_ERR.bin`。完整日志采集、批量评估和雅可比检查命令见[复现步骤](results/hku_main_building.md#从源码复测)。

## 生成对比图 · Render maps

将两份 YAML 中的 `lidar.is_save_pointcloud` 设为 `true`，然后运行上述两个离线命令。每种算法在本序列上约需 4.1 GiB 输出空间。全局地图 `lins_map.pcd` 从每个被边缘化的关键帧随机保留约 10% 的点，`PointClouds/pcd/` 和 `PointClouds/lidar_pose.csv` 保存完整关键帧点云及其位姿。

在仓库根目录执行以下命令。将两个路径替换为相应的实际运行目录。绘图使用 Python 3、NumPy、SciPy、Matplotlib 和 Open3D。

```bash
python3 -m pip install numpy scipy matplotlib open3d
ff=/data/r3live/hku_main_building/ff_lins_output/TYYYYMMDDhhmmss
ba=/data/r3live/hku_main_building/ba_lins_output/TYYYYMMDDhhmmss
python3 scripts/compare_maps.py "$ff" "$ba" results/hku_pointclouds.png
```

## 代码导航 · Implementation

| 环节 | 入口 |
| --- | --- |
| ROS 消息、离线读包 | [ROS/fusion.cc](ROS/fusion.cc) |
| 初始化、惯导传播、关键帧调度 | [ff_lins.cc](ff_lins/ff_lins/ff_lins.cc) |
| 去畸变、局部地图、跨帧共面关联 | [lidar_map.cc](ff_lins/lidar/lidar_map.cc) |
| 双帧残差与多帧残差 | [lidar_factor.cc](ff_lins/factors/lidar_factor.cc) · [lidar_ba_factor.cc](ff_lins/factors/lidar_ba_factor.cc) |
| 因子装配、两阶段求解、边缘化 | [optimizer.cc](ff_lins/ff_lins/optimizer.cc) |

BA 模式选择各参考帧五近邻中的最近点，至少五个不同关键帧形成一个约束。每次求值重新拟合平面，使用平均平方点面距离 Γ 构造残差。雅可比按论文近似忽略平面参数导数。启动阶段和没有有效 BA 约束时自动使用双帧因子。复现配置按 2 cm 点距噪声假设设置 Γ 标准差下限，并用单线程 Ceres 提高重复性。

## 参考文献 · References

- Hailiang Tang et al. *BA-LINS: A Frame-to-Frame Bundle Adjustment for LiDAR-Inertial Navigation*, 2024. [arXiv:2401.11491](https://arxiv.org/abs/2401.11491)
- Hailiang Tang et al. *FF-LINS: A Consistent Frame-to-Frame Solid-State-LiDAR-Inertial State Estimator*, IEEE RA-L, 2023. [Preprint](paper/FF-LINS-Preprint.pdf)
