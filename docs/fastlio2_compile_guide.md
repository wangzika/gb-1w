# FAST-LIO2 编译与运行指南 (MID-360 + ROS2 Humble)

本文档详细说明如何在 GB-1W 机器人上编译并运行 FAST-LIO2（Fast LiDAR-Inertial Odometry 2），实现基于 Livox MID-360 激光雷达 + 内置 IMU 的高精度实时里程计与建图。

---

## 一、背景：为什么需要 FAST-LIO2

### 当前架构（里程计来自机器人 SDK）

```
机器人 SDK (eCAL/protobuf)
  → mc_sdk_bridge
    → /highlevel_robotstate
      → odom_bridge          ← 只是数据格式转换，没有融合 LiDAR
        → /odom + /tf
```

**问题：** 机器人 SDK 自带的里程计精度有限（轮式编码器 + 本体 IMU 推算），长时间运行会产生严重漂移，无法满足 SLAM 建图和精确导航的需求。

### 引入 FAST-LIO2 后的架构

```
MID-360 LiDAR ──→ /livox/lidar (PointCloud2)
MID-360 IMU  ──→ /livox/imu  (Imu)
                        │
                FAST-LIO2 (紧耦合 LiDAR-IMU 融合)
                        │
                /Odometry          ← 高精度里程计（替代 odom_bridge）
                /tf (odom→base_link)
                /cloud_registered  ← 全局配准点云（用于建图）
                        │
                AMCL + 地图        ← Nav2 使用高精度里程计进行定位
```

**收益：**
- 里程计精度大幅提升（LiDAR-IMU 紧耦合，厘米级定位）
- 实时输出全局一致的点云地图（`/cloud_registered`）
- 支持在运动状态下实时建图，无需停顿
- 与 MID-360 原生适配，开箱即用

---

## 二、重要提示：两个 Livox 驱动的区别

这是最容易踩坑的地方。项目中存在两个不同的 Livox ROS 驱动：

| 驱动包名 | 仓库 | 用途 |
|----------|------|------|
| `livox_ros2_driver` | https://github.com/Livox-SDK/livox_ros2_driver | Nav2 障碍物检测（上一份说明编译的） |
| `livox_ros_driver2` | https://github.com/Livox-SDK/livox_ros_driver2 | **FAST-LIO2 专用**，发布自定义点云格式 |

> **关键区别：** FAST-LIO2 的原始实现依赖 `livox_ros_driver2`（livox 官方旧版 ROS 驱动的 ROS2 封装），它发布的点云消息格式与 `livox_ros2_driver` 不同。
>
> **实际建议：** 在 GB-1W 场景下，你可以**统一使用 `livox_ros_driver2`**，它既满足 FAST-LIO2 的需求，也能为 Nav2 的代价地图提供 PointCloud2 数据（Nav2 只关心 xyz 坐标，格式差异无影响）。

---

## 三、环境准备

### 3.1 系统依赖安装

```bash
# 基础编译工具
sudo apt install -y build-essential cmake git

# Eigen3（线性代数库）
sudo apt install -y libeigen3-dev

# PCL（点云库）
sudo apt install -y libpcl-dev libpcl-conversions-dev

# Ceres Solver（非线性优化库 — 部分 FAST-LIO2 变体需要）
sudo apt install -y libceres-dev

# ROS2 依赖
sudo apt install -y ros-humble-pcl-ros ros-humble-tf2-ros ros-humble-tf2-eigen
```

### 3.2 编译 Sophus（李群/李代数库）

FAST-LIO2 使用 Sophus 处理 SE(3) 位姿运算。Ubuntu 22.04 的 `libsophus-dev` 版本可能不兼容，建议从源码编译。

```bash
cd ~
git clone https://github.com/strasdat/Sophus.git
cd Sophus
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DSOPHUS_USE_BASIC_LOGGING=ON
make -j$(nproc)
sudo make install
```

> 安装位置：头文件 → `/usr/local/include/sophus/`，库文件 → `/usr/local/lib/libSophus.so`

### 3.3 网络配置（与 MID-360 通信）

如果之前已经配过（按 Livox 编译说明中的步骤），跳过即可。

```bash
# 确认网口 IP 是 192.168.1.5（MID-360 默认在同一子网）
ip addr show
# 如果没有配，临时设置：
sudo ip addr add 192.168.1.5/24 dev eth0   # 替换 eth0 为实际网口
```

---

## 四、编译 FAST-LIO2

### 4.1 创建工作空间并克隆代码

```bash
# 创建工作空间
mkdir -p ~/ws_slam/src
cd ~/ws_slam/src

# 1. 克隆 livox_ros_driver2（FAST-LIO2 依赖的 Livox 驱动）
git clone https://github.com/Livox-SDK/livox_ros_driver2.git

# 2. 克隆 FAST-LIO2
git clone https://github.com/hku-mars/FAST_LIO.git

# 3. 确认目录结构
ls -la
# 应该看到:
#   livox_ros_driver2/
#   FAST_LIO/
```

### 4.2 编译 livox_ros_driver2

```bash
cd ~/ws_slam
source /opt/ros/humble/setup.bash

# 先单独编译 livox_ros_driver2（它不依赖其他自定义包）
colcon build --symlink-install --packages-select livox_ros_driver2 --cmake-args -DCMAKE_BUILD_TYPE=Release
```

> 注意：如果之前安装过 `Livox-SDK2` 的静态库到 `/usr/local/lib/`，`livox_ros_driver2` 也会链接旧版 `Livox-SDK`，可能产生冲突。如遇链接错误，参考上一份 Livox 编译说明的 3.1 节清理冲突。

### 4.3 编译 FAST-LIO2

```bash
cd ~/ws_slam
source install/setup.bash   # 加载 livox_ros_driver2

# 编译 FAST_LIO
colcon build --symlink-install --packages-select fast_lio --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### 4.4 常见编译问题

| 问题 | 原因 | 解决方法 |
|------|------|----------|
| `Sophus not found` | Sophus 未安装或版本不对 | 从源码编译 Sophus（见 3.2 节），然后清理 build 重编译 |
| `Eigen3 not found` | 缺少 Eigen | `sudo apt install libeigen3-dev` |
| `PCL not found` | 缺少 PCL | `sudo apt install libpcl-dev` |
| `livox_ros_driver2/msg/CustomMsg.h` 找不到 | `livox_ros_driver2` 未编译 | 先 source `~/ws_slam/install/setup.bash`，再编译 FAST_LIO |
| `#include <pcl/filters/voxel_grid.h>` 找不到 | 缺少 pcl_conversions | `sudo apt install ros-humble-pcl-ros` |
| CMake 报 `fast_lio` 包找不到 | 目录名不匹配 | 确保 FAST_LIO 仓库目录名为 `FAST_LIO`，且 `package.xml` 中 `<name>` 为 `fast_lio` |

---

## 五、配置 FAST-LIO2

### 5.1 修改 Livox 驱动配置文件

编辑 `livox_ros_driver2` 的配置文件，填入你的 MID-360 实际广播码：

```bash
nano ~/ws_slam/src/livox_ros_driver2/config/MID360_config.json
```

示例配置：
```json
{
    "lidar_config": [
        {
            "broadcast_code": "你的MID360实际广播码",
            "enable_connect": true,
            "return_mode": 1,
            "coordinate": 0,
            "enable_fan": true
        }
    ]
}
```

### 5.2 修改 FAST-LIO2 YAML 配置文件

```bash
nano ~/ws_slam/src/FAST_LIO/config/mid360.yaml
```

核心配置如下（根据实际安装位置和参数调整）：

```yaml
# ============================================================
# FAST-LIO2 参数配置 — MID-360
# ============================================================

common:
  lidar_type: "avia"             # MID-360 兼容 avia 数据格式
  scan_rate: 10                  # MID-360 扫描频率 10Hz
  imu_rate: 200                  # MID-360 内置 IMU 200Hz

preprocess:
  # ---- 点云预处理 ----
  lidar: "livox"                 # LiDAR 类型
  blind: 0.5                     # 盲区距离（米），雷达中心 0.5m 内忽略
  time_scale: 1e-3               # MID-360 时间戳单位（毫秒 → 秒）
  point_filter_num: 1            # 降采样间隔：1 = 保留每个点
  filter_num: 1                  # 体素滤波间隔

  # ---- 外参标定：LiDAR → IMU ----
  # MID-360 内置 IMU 与雷达本体几乎重合，以下为近似值
  # 精确值需通过标定工具获得（如 imu_lidar_calibration）
  extrinsic_est_en: false        # 是否在线估计外参（初次使用建议 false）
  extrinsic_T: [-0.011, 0.014, 0.0]     # 平移 (x, y, z) 单位：米
  extrinsic_R: [1.0, 0.0, 0.0,          # 旋转矩阵（通常近似单位阵）
                0.0, 1.0, 0.0,
                0.0, 0.0, 1.0]

mapping:
  # ---- 建图参数 ----
  imu_en: true                   # 启用 IMU
  gravity_align: true            # 重力对齐（推荐开启，提升初始收敛）
  gravity_align_time: 5.0        # 重力对齐初始化时间（秒）

  # 后端优化
  max_iterations: 4              # IEKF 迭代次数
  filter_size_corner: 0.2        # 角点降采样分辨率（米）
  filter_size_surf: 0.4          # 面点降采样分辨率（米）
  filter_size_map: 0.2           # 地图点降采样分辨率（米）
  cube_side_length: 1000.0       # ikd-Tree 立方体边长（米）

  # 点云匹配
  match_s: 0.95                  # 匹配比例
  lidar_undistortion: true       # 运动畸变校正（强烈建议开启）
  det_range: 80.0                # 有效检测距离（米）

  # 初始位姿
  init_pose: [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]  # x, y, z, qw, qx, qy, qz

  # 点云发布
  pub_skip: 1                    # 每 N 帧发布一次（1 = 每帧发布）
  pub_skip_num: 1

  # 地图保存
  save_pcd: false                # 是否自动保存 PCD 地图
  pcd_save_path: "~/maps/"

# IMU 内参校准
imu:
  acc_scale: 1.0                 # 加速度计比例因子
  gyr_scale: 1.0                 # 陀螺仪比例因子
  acc_bias: [0.0, 0.0, 0.0]     # 加速度计偏置
  gyr_bias: [0.0, 0.0, 0.0]     # 陀螺仪偏置
```

### 5.3 修改 FAST-LIO2 启动文件

检查并修改启动文件中的话题名称：

```bash
nano ~/ws_slam/src/FAST_LIO/launch/mapping_mid360.launch.py
```

确认关键参数：
```python
# 话题映射
'feature_extract_en': True,     # 启用特征提取
'point_filter_num': 1,
'imu_topic': '/livox/imu',      # IMU 话题
'lidar_topic': '/livox/lidar',  # LiDAR 点云话题
'gravity_align': True,          # 重力对齐
```

---

## 六、运行 FAST-LIO2

### 6.1 启动流程

分别在三个终端中执行：

**终端 1：启动 Livox 驱动**
```bash
source /opt/ros/humble/setup.bash
source ~/ws_slam/install/setup.bash

# 启动 MID-360 驱动
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

> 等待终端输出雷达连接成功的信息（如 `MID360 connected`），再继续下一步。

**终端 2：启动 FAST-LIO2**
```bash
source /opt/ros/humble/setup.bash
source ~/ws_slam/install/setup.bash

# 启动 FAST-LIO2（MID-360 专用启动文件）
ros2 launch fast_lio mapping_mid360.launch.py
```

**终端 3：启动 RViz2 可视化**
```bash
source /opt/ros/humble/setup.bash

rviz2 -d ~/ws_slam/src/FAST_LIO/launch/mid360.rviz
```

### 6.2 验证运行状态

```bash
# 检查话题
ros2 topic list
# 应看到：
#   /livox/lidar          ← LiDAR 点云（来自 livox_ros_driver2）
#   /livox/imu            ← IMU 数据
#   /Odometry             ← FAST-LIO2 输出的里程计
#   /cloud_registered     ← 全局配准点云（地图）
#   /path                 ← 轨迹路径
#   /tf                   ← odom → base_link 变换

# 查看里程计频率
ros2 topic hz /Odometry
# 应与 LiDAR 帧率一致（~10Hz）

# 检查 TF 树
ros2 run tf2_tools view_frames
# 应显示: odom → base_link (由 FAST-LIO2 发布)

# 查看运行日志
ros2 node info /fast_lio_node
```

### 6.3 运动测试

1. 机器人上电，确保 MID-360 绿灯常亮
2. 启动上述三个终端
3. 用手柄/键盘遥操作让机器人缓慢移动（建议 0.3 m/s 以下）
4. 在 RViz2 中观察：
   - 红色点云：当前帧点云
   - 白色点云：全局地图（`/cloud_registered`）
   - 绿色线条：运动轨迹（`/path`）
5. 移动 10-20 米后再回到起点，检查点云地图是否闭合（无明显断层 = 精度良好）

---

## 七、集成到 GB-1W 巡检系统

### 7.1 架构变更

引入 FAST-LIO2 后，`odom_bridge` 节点需要**禁用**（否则会和 FAST-LIO2 竞争 `/odom` 和 `/tf` 话题）。

修改 `bridges.launch.py`，注释掉 odom_bridge（保留 cmd_vel_bridge）：
```python
# odom_bridge 被 FAST-LIO2 替代，不再启动
# odom_node = Node(...)
```

或者通过参数控制：
```python
# 在 patrol_params.yaml 中设置
odom_bridge:
  ros__parameters:
    enable: false    # 禁用 odom_bridge
```

### 7.2 TF 树整合

FAST-LIO2 发布 `odom → base_link` 的 TF，Nav2 的 AMCL 发布 `map → odom` 的 TF，完整的 TF 树：

```
map ──(AMCL)──→ odom ──(FAST-LIO2)──→ base_link ──(static)──→ livox_frame
```

需要配置静态 TF（LiDAR 外参）：
```bash
# 在 navigation.launch.py 中添加静态 TF
# MID-360 安装位姿相对于 base_link 的变换
ros2 run tf2_ros static_transform_publisher \
    0.3 0.0 0.5 0.0 0.0 0.0 \   # x y z roll pitch yaw（根据实际安装位置修改）
    base_link livox_frame
```

### 7.3 Nav2 代价地图话题调整

如果从 `livox_ros2_driver` 切换到 `livox_ros_driver2`，确认 `nav2_params.yaml` 中障碍物层订阅的话题名正确：

```yaml
obstacle_layer:
  plugin: "nav2_costmap_2d::ObstacleLayer"
  observation_sources: laser_scan_sensor
  laser_scan_sensor:
    topic: /livox/lidar          # livox_ros_driver2 默认话题名
    sensor_frame: livox_frame
    max_obstacle_height: 1.5
    min_obstacle_height: 0.1
    obstacle_max_range: 5.0
    obstacle_min_range: 0.3
    ...
```

### 7.4 完整巡检启动流程

```bash
# 1. 启动传感器（Livox 驱动）
source ~/ws_slam/install/setup.bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py

# 2. 启动 FAST-LIO2
ros2 launch fast_lio mapping_mid360.launch.py

# 3. 启动 GB-1W 巡检系统（禁用 odom_bridge）
source ~/gb_1w_ws/install/setup.bash
ros2 launch gb_1w_patrol patrol_bringup.launch.py
```

### 7.5 环境建图流程（SLAM）

这是你 PROGRESS.md 中标记的高优先级任务：

```bash
# 1. 启动 FAST-LIO2 + Livox 驱动
# 2. 用键盘遥操作（keyboard_teleop）驾驶机器人遍历整个环境
# 3. 确保经过所有需要建图的区域
# 4. FAST-LIO2 实时输出 /cloud_registered（全局点云地图）
# 5. 录制地图点云
ros2 bag record /cloud_registered /Odometry /tf -o my_map_bag

# 6. 将点云地图转换为 Nav2 可用的 2D 占用栅格地图
#    使用 pcd2pgm 或 octomap_server 等工具
```

---

## 八、关键文件路径速查

| 文件 | 路径 |
|------|------|
| SLAM 工作空间 | `~/ws_slam/` |
| livox_ros_driver2 源码 | `~/ws_slam/src/livox_ros_driver2/` |
| FAST-LIO2 源码 | `~/ws_slam/src/FAST_LIO/` |
| MID-360 驱动配置 | `~/ws_slam/src/livox_ros_driver2/config/MID360_config.json` |
| FAST-LIO2 算法参数 | `~/ws_slam/src/FAST_LIO/config/mid360.yaml` |
| FAST-LIO2 启动文件 | `~/ws_slam/src/FAST_LIO/launch/mapping_mid360.launch.py` |
| RViz 可视化配置 | `~/ws_slam/src/FAST_LIO/launch/mid360.rviz` |
| 里程计话题 | `/Odometry` (nav_msgs/Odometry) |
| 全局点云地图话题 | `/cloud_registered` (sensor_msgs/PointCloud2) |
| 轨迹话题 | `/path` (nav_msgs/Path) |

---

## 九、快速排错清单

| 现象 | 排查步骤 |
|------|----------|
| FAST-LIO2 启动后无输出 | ① 确认 `/livox/lidar` 有数据 (`ros2 topic hz`) ② 确认 `/livox/imu` 有数据 ③ 确认 YAML 中 `imu_topic` 和 `lidar_topic` 正确 |
| 点云地图发散/飞掉 | ① 降低机器人移动速度（<0.3 m/s）② 确保初始几秒静止不动（重力对齐）③ 检查 `extrinsic_T` / `extrinsic_R` 是否正确 |
| 里程计漂移严重 | ① 环境特征是否足够（白墙/空旷区域会导致退化）② 检查 IMU 数据是否正常 ③ 降低 `filter_size_map` 提高分辨率 |
| `ros2 topic list` 无 `/livox/lidar` | ① MID-360 是否上电 ② 网络 ping 192.168.1.3 ③ broadcast_code 是否正确 |
| RViz 中看不到点云 | ① Fixed Frame 设为 `odom` ② 添加 PointCloud2 话题 `/cloud_registered` ③ 调整 Decay Time |
| 编译时 Sophus 链接失败 | 确保从源码编译 Sophus（`master` 分支），而非 apt 安装的旧版本 |
