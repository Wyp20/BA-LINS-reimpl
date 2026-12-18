# BA-LINS 复现实验记录

## 最终验收

同一 Release 构建在 R3LIVE hku_main_building 全包上三次均为 **0.591892 m**，低于论文表 II 的 0.65 m。表中 FF 是本仓库关闭 BA、启用双帧约束的对照。首尾误差衡量返回起点时的漂移，数据集缺少全程真值，无法据此报告 ATE 或其他序列上的精度。

|运行目录|方案|首尾误差 m|程序耗时 s|
|---|---|---:|---:|
|ff|FF 对照|1.030306|279.228|
|ba|原始 BA|4.496655|336.116|
|boundary|修正待消元范围|1.132795|569.224|
|boundary_nn|再改为第一近邻|1.050232|454.178|
|retained|再排除已剔除因子|1.189560|268.263|
|retained_floor|再加厚度噪声下限，筛选实验|0.471131|543.190|
|ordered1|最终单线程求解与有序输出|0.591892|239.240|
|ordered2|同上|0.591892|237.140|
|ordered3|同上|0.591892|238.173|

双线程复测为 0.744800、0.626857、0.383920 m。历史最低值保存在 final3。选择单线程 Ceres 以提高可重复性，点云处理保留双线程 TBB。完整对比见 [36 次完整运行](hku_main_building.csv)。实验在同一序列上筛选参数，跨数据集表现尚待验证。

每次验收的原始位移差为 (0.052504398, 0.544749132, 0.225448961) m。每条轨迹有 236602 个严格递增的时间戳，最大间隔 5.118 ms。三份 trajectory.csv 的 SHA-256 均为 `1478d2de64d1e2bcad47500629d2bb166e842fff299f359f378c00f1f669a926`。

每次共 2565 轮优化。启动阶段 3 轮使用双帧约束，其余 2562 轮均有非零的 BA 位姿雅可比范数中位数，且在剔除后仍有 BA 约束。合计加入 1414738 个 BA 块，剔除 32543 个，第二阶段保留 1382195 个。原始输出根目录为 `/data/r3live/repro_1faee5d`，各运行名对应同名子目录。

## 版本与记录

工作版本为 1faee5dcd933187f5f755a49e27aa3b2fc1b402d。每个运行目录保存 version、source.patch、config.yaml、run.log、二进制校验值和时间戳子目录内的原始轨迹。以 source.patch 和对应配置区分同一提交下的版本。初始两组运行使用原工作区增量 Release 构建，后续代码实验使用该提交独立导出的 catkin 工作区。

## 评估

BA-LINS v2 表 II 的 hku_main_building 参考值为 FF 1.20 m、BA 0.65 m。完整包长 1170.43 s，含 238651 条 IMU 和 11703 条 Livox 消息，使用 rosbag 直接读取。数据从静止转入运动时初始化，首个输出状态约 26135.012 s，末个约 27295.354 s。以 trajectory.csv 首尾原始三维位置差的欧氏范数计分。无闭环、轨迹配准、终点约束或轨迹修订。全包终止标志、轨迹跨度、BA 加入及剔除日志共同用于验收。耗时取主程序记录，受并发负载影响。相对 FF 的航向仅用于诊断。完整结果见 results.csv。

## 实现核查

- FF-LINS III.A、III.B 采用 0.5 m 体素、0.4 m 或 10° 关键帧门槛及局部五近邻平面。代码还设有约 0.5 s 的间隔上限和源点预抽样。地图由原始去畸变点累积后体素化。
- IMU 在 ROS 入口从前左上变换至前右下，零速检测后用角增量估计零偏、重力调平，启动航向为零。日志确认进入零速分支。初始外参四元数按 xyzw 读取，绕 x 轴转 180° 与轴系变换一致。启动状态时刻 26134 s，首个保存状态已发生位移。
- BA-LINS IV.C 描述第一近邻，V.E 第二近邻为消融结果。两者均要求至少五个不同关键帧。代码通过局部五邻域拟合计算 Γ，公式 14 用各参考帧局部 Γ 的二阶原点矩估计方差。基线在粗差判别时对点距标准差设 0.1 m 下限，Γ 标准差还受权重上限 10000 的限制。配置中声称对因子使用 √2·0.1² 下限的注释与实际实现不符。
- 公式 9–13 在每次 Evaluate 时重新用 PCA 拟合平面，标量残差为平均平方距离除以 Γ 标准差。按 PoseManifold::Plus 右扰动、步长 1e-6，100 组五至十帧随机样本，覆盖位姿、外参和时间差，共 5176 个标量偏导，最大绝对偏差 3.1316e-8。仅验证默认 Γ 模式。
- 边缘化把第一个保留节点的时间当作待消元上界，原 BA 使用包含该时刻的条件，IMU、先验和实际队列移除采用半开范围。boundary 按 state_index < num_marg 统一范围。rejection 用残差 ID 追踪来源，避免第一次求解后已剔除的异常因子重入边缘化。
- ba 和 ff 为原配置及同参数关闭 BA 的基线。nearest 只换第一近邻。strict、strict2 在 rejection 基础上去掉粗差门槛的 0.1 m 下限，分别取第一、第二近邻。voxel 去掉源点预抽样，floor 和 floor2 测试 2 cm 点距噪声按式 7 换算出的 Γ 标准差下限。
- boundary 和 boundary_nn 单独修正边缘化范围，分别用第二和第一近邻。retained 系列叠加异常因子剔除。corrected 系列再改用严格 3σ。后缀 voxel 与 floor 的含义同上。
- inliers 与 paper 要求源点保留并重算内点协方差，分别使用原边界和修正边界，两者均发散。corrected2 严格门槛配第二近邻同样发散。提前终止的轨迹保留在相应目录，记录见 failed.txt。retained2 启动时端口冲突，已用 retained2_retry 重试。

## 追加实验和复现性

- retained_floor 采用 0.02 m 作为点面噪声下限的工程假设。由式 7 换算得到 Γ 标准差下限 5.65685425×10⁻⁴ m²。粗差筛选仍沿用 FF 的 0.1 m 点距标准差下限。该假设和这层截断是本复现的实现选择。
- leveling 使用静止期间的实测平均采样间隔和单位重力方向，严格 3σ 下竖直方向明显漂移。bootstrap 延后 BA 至满窗，之前使用 FF。bootstrap2 为第二近邻，bootstrap_refine 利用最近一帧匹配结果优化关联初值，bootstrap_voxel 使用全点体素化。
- retained_floor 是筛选实验。final1_retry、final2、final3 是同参数重编译后的独立复测，final1 首次启动因 ROS 端口冲突未进入数据处理。二进制与依赖库摘要在各自 binary.sha256。final 系列修改了异常因子来源表类型别名及补充双帧消融模式下的边缘化覆盖集合，默认模式下因子策略一致。
- serial 系列使用单线程 Ceres、双线程 TBB、满窗后引入 BA 和严格 3σ。增量构建复用了 bootstrap 雷达库，原补丁保存在 as_recorded.patch，source.patch 按实际链接实现补全。独立干净构建 clean_control 重现了同样的 0.644661 m。measured 在此基础上用起始静止 7 s 的 IMU 相邻差估计白噪声。noise.py 中按相邻差标准差除以 √2 估计各轴噪声，再按采样间隔、小时及角度单位换算。三轴均方根给出 ARW 0.77 °/√h 和 VRW 0.28 m/s/√h。短时白噪声估计无法覆盖运动振动和慢变漂移。
- validate1 至 validate3 在当前工作区使用单线程 BA 求解、第一近邻和 2 cm 噪声下限，前三次优化使用双帧因子。与 serial 分支不同，允许五帧起构造 BA，并保留原 0.1 m 粗差门槛下限。三组误差均为 0.591892 m，但异步输出中分别发现 117、101、98 个非递增时间戳。ordered1 至 ordered3 在每批写完后复用缓冲区，并在退出时等待最后一批写完，再做完整验收。
- 中断实验 inliers、paper、corrected2 的程序耗时分别为 281.308、127.184、122.240 s。retained2 和 final1 在 ROS 启动阶段失败，耗时 11.55、11.13 s。这五组没有完整端到端误差，均未计入完整包 CSV。

## 点云对照与重构回归

整理代码后，用同一完整包重新导出两种地图。下表记录开启点云保存的运行，单独列出以区分前面关闭保存的 36 次实验。两次运行均生成 2556 份被边缘化的关键帧点云，每份位姿与编号一一对应。完整输出保存在本机 `~/BA-LINS_ws/maps/{ff,ba}/T20261217190905/`。

|方法|首尾误差 m|程序耗时 s|全局地图点数|保留 BA 的优化轮数|
|---|---:|---:|---:|---:|
|FF-LINS|1.030306|217.489|26,876,081|0|
|BA-LINS|0.591892|261.528|26,876,080|2562|

两个进程并行运行，FF 使用双线程 Ceres，BA 使用单线程 Ceres。导图运行的耗时包含关键帧和全局地图写盘。BA 原始轨迹哈希与 ordered1 至 ordered3 完全相同。全局地图按关键帧独立抽样，局部剖面使用未抽样的关键帧文件。[对比图](hku_pointclouds.png) · [生成步骤](../README.md#生成对比图--render-maps)

## 从源码复测

使用 ROS Noetic、Ceres 2.2.0 和已构建的 Livox 驱动。以下命令从工作区根目录构建，逐次启动独立的 ROS master。离线节点使用 required 属性，数据处理结束时自动退出静态坐标变换发布器。

```bash
set -e
cd ~/BA-LINS_ws
source ~/ws_livox/devel/setup.bash
catkin_make -j4 -DCMAKE_BUILD_TYPE=Release -DCeres_DIR="$HOME/.local/lib/cmake/Ceres"
source devel/setup.bash
export LD_LIBRARY_PATH="$HOME/.local/lib:$LD_LIBRARY_PATH"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2 TBB_NUM_THREADS=2
unset LIO_BAG_START_SEC LIO_BAG_DURATION_SEC
cd src/BA-LINS
bag=/data/r3live/hku_main_building/hku_main_building.bag
out=$(mktemp -d)
for i in 1 2 3
do
    run="$out/ordered$i"
    mkdir "$run"
    git rev-parse HEAD > "$run/version"
    git diff HEAD > "$run/source.patch"
    sed "s|^outputpath:.*|outputpath: '$run'|" config/ba_lins_r3live.yaml > "$run/config.yaml"
    port=$((18600 + 11*i))
    export ROS_MASTER_URI="http://localhost:$port"
    taskset -c "$((4*i-4))-$((4*i-1))" roslaunch -p "$port" ba_lins ba_lins_read.launch \
        configfile:="$run/config.yaml" bagfile:="$bag" > "$run/run.log" 2>&1
done
python3 scripts/evaluate_ba.py "$out"/ordered? > "$out/results.csv"
cat "$out/results.csv"
```

本次验收三个进程并行运行，分别使用 CPU 0–3、4–7、8–11。将上面的循环用于顺序复测时，耗时会随机器负载变化。

在项目根目录执行以下命令检查解析雅可比。编译和运行均使用同一工作区的动态库。

```bash
g++ -std=c++17 -Iff_lins -I/usr/include/eigen3 -I"$HOME/.local/include" \
    -I/usr/include/pcl-1.10 scripts/check_ba_jacobian.cc -L../../devel/lib \
    -Wl,-rpath,"$PWD/../../devel/lib:$HOME/.local/lib" -lfactors -lcommon \
    -L"$HOME/.local/lib" -lceres -o "$out/check_ba"
"$out/check_ba"
```

论文依据为 BA-LINS v2 第 IV 节与表 II、VI，以及 FF-LINS 第 III 节。前者本机文件为 `~/Downloads/2401.11491v2.pdf`，后者位于 `paper/FF-LINS-Preprint.pdf`。 [BA-LINS 论文](https://arxiv.org/abs/2401.11491)
