# BA-LINS-reimpl (unofficial reproduction)

> **Disclaimer:** This is an **unofficial reimplementation / reproduction** of the BA-LINS method described in arXiv:2401.11491. It is **not** released by the paper authors (i2Nav / Wuhan University) and is **not** an official BA-LINS codebase.

Built on the improved FF-LINS package in [Wyp20/LIO](https://github.com/Wyp20/LIO) (`src/FF-LINS`), following:

- Hailiang Tang et al., [*BA-LINS: A Frame-to-Frame Bundle Adjustment for LiDAR-Inertial Navigation*](https://arxiv.org/abs/2401.11491), 2024.
- Hailiang Tang et al., [*FF-LINS*](https://github.com/i2Nav-WHU/FF-LINS) (official FF-LINS; our base is the improved tree under Wyp20/LIO).

中文说明见下文。

## What is implemented

- Sliding-window FGO with IMU preintegration and marginalization (from FF-LINS)
- Online LiDAR–IMU extrinsics and time-delay calibration
- **Same-plane multi-keyframe association** across the window (≥5 keyframes)
- **Plane-thickness BA residual** with analytical Jacobians (paper eqs. 9–13)
- **Adaptive covariance** from five-NN plane thicknesses (eq. 14)
- Config toggles: `use_lidar_ba`, `use_pairwise_lidar_factor` (ablation / fallback)

## Intentional deviations

- Package name is `ba_lins`; core sources remain under the `ff_lins/` directory for a smaller diff against the improved FF-LINS base.
- Livox support is **enabled** (the LIO workspace copy of FF-LINS had `-DDISABLE_LIVOX` for Hesai/PointCloud2 eval).
- Pairwise F2F `LidarFactor` is optional via config (paper BA-LINS replaces it with BA factors).
- ∂(n,d)/∂state is omitted in Jacobians, matching the paper’s approximation.

## Prerequisites (this machine: Ubuntu 20.04 / ROS Noetic)

```bash
# ROS Noetic, PCL, TBB, yaml-cpp, glog, Eigen
sudo apt install ros-noetic-desktop-full libeigen3-dev libgoogle-glog-dev \
  libtbb-dev libyaml-cpp-dev libpcl-dev

# Ceres >= 2.1 (system apt is 1.14 — use a local install, e.g. ~/.local)
# Overlay or build livox_ros_driver (e.g. source ~/ws_livox/devel/setup.bash)
```

## Build

```bash
mkdir -p ~/BA-LINS_ws/src
cd ~/BA-LINS_ws/src
git clone git@github.com:Wyp20/BA-LINS-reimpl.git BA-LINS

cd ~/BA-LINS_ws
source /opt/ros/noetic/setup.bash
# if needed: source ~/ws_livox/devel/setup.bash
catkin_make -j$(nproc) -DCMAKE_BUILD_TYPE=Release \
  -DCeres_DIR=$HOME/.local/lib/cmake/Ceres
```

## Run on R3LIVE `hku_main_building`

```bash
source ~/BA-LINS_ws/devel/setup.bash
# Edit outputpath in config/ba_lins_r3live.yaml if needed
roslaunch ba_lins ba_lins_read.launch \
  configfile:=$(rospack find ba_lins)/config/ba_lins_r3live.yaml \
  bagfile:=/data/r3live/hku_main_building/hku_main_building.bag
```

Dataset (official): [R3LIVE-dataset](https://github.com/ziv-lin/r3live_dataset) — OneDrive / Baidu / Google Drive mirrors. Place the bag at `/data/r3live/hku_main_building/hku_main_building.bag`.

R3LIVE sequences return to the origin; report **end-to-end translation error** as in the BA-LINS paper.

## Citation

```
Hailiang Tang et al., "BA-LINS: A Frame-to-Frame Bundle Adjustment for
LiDAR-Inertial Navigation," arXiv:2401.11491, 2024.
Hailiang Tang et al., "FF-LINS: A Consistent Frame-to-Frame Solid-State-
LiDAR-Inertial State Estimator," IEEE RA-L, 2023.
```

---

## 中文

**声明：** 本仓库是对 BA-LINS 论文方法的**非官方复现**，基于 [Wyp20/LIO](https://github.com/Wyp20/LIO) 中改进版 FF-LINS（`src/FF-LINS`），**不是**论文原作者的官方代码发布。

实现内容包括同平面多帧关联、平面厚度 BA 残差与自适应协方差，并与 IMU 预积分在滑动窗口因子图中紧耦合。

构建与运行命令见上文。评估序列为 R3LIVE `hku_main_building`，指标为端到端位置误差（该序列无完整位姿真值）。
