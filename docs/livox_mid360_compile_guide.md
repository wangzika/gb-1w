# Livox MID-360 ROS2 驱动编译与运行指南

本文档详细说明如何在 GB-1W 机器人板载计算机（Ubuntu 22.04 + ROS2 Humble）上编译并运行 Livox MID-360 激光雷达驱动。

---

## 一、整体架构说明

```
MID-360 雷达                    板载计算机 (Ubuntu 22.04)
┌─────────────┐                ┌──────────────────────────────┐
│  IP:        │   UDP 广播     │  网口 IP: 192.168.1.5        │
│  192.168.1.3│ ◄──────────►  │                              │
│  (默认)     │   点云/IMU    │  livox_ros2_driver (ROS2节点) │
│             │                │    ↓                         │
│  broadcast  │                │  /livox/lidar (PointCloud2)  │
│  code:      │                │  /livox/imu  (Imu)           │
│  0TXXX...   │                │                              │
└─────────────┘                └──────────────────────────────┘
```

**关键依赖链：**
```
livox_ros2_driver (ROS2 节点)
  └── livox_interfaces (自定义ROS2消息)
  └── livox_sdk_vendor (自动拉取并编译 Livox-SDK v2.3.1)
        └── Livox-SDK (v2.3.1, 旧版SDK, 支持MID-360)
```

> **重要：** `livox_ros2_driver` 使用的是旧版 **Livox-SDK v2.3.1**（由 `livox_sdk_vendor` 自动下载编译），**不是** 项目中的 `Livox-SDK2`。请不要将两者混淆。

---

## 二、环境准备

### 2.1 确认系统环境

```bash
# 确认 Ubuntu 版本
lsb_release -a
# 应输出: Ubuntu 22.04.x LTS

# 确认 ROS2 Humble 已安装并正常工作
source /opt/ros/humble/setup.bash
ros2 --version
# 应输出类似: 0.0.0 (Humble Hawksbill)

# 确认 colcon 编译工具已安装
colcon --version
# 如果没有安装，执行：
sudo apt install python3-colcon-common-extensions
```

### 2.2 安装系统依赖

```bash
# PCL (点云库) — 必需
sudo apt install -y libpcl-dev libpcl-conversions-dev

# APR (Apache Portable Runtime) — 可选但建议安装
sudo apt install -y libapr1-dev

# ROS2 相关依赖
sudo apt install -y ros-humble-rosbag2 ros-humble-rviz2

# 编译工具链
sudo apt install -y build-essential cmake git
```

### 2.3 配置 MID-360 网络

MID-360 默认通过 UDP 广播通信，板载计算机需要配置静态 IP。

**方法一：临时配置（重启后失效，用于测试）**
```bash
# 假设连接 MID-360 的网口是 eth0，用 ip addr 确认
sudo ip addr add 192.168.1.5/24 dev eth0
# 或者修改已有IP
sudo ip addr flush dev eth0
sudo ip addr add 192.168.1.5/24 dev eth0
```

**方法二：永久配置（推荐，使用 Netplan）**
```bash
# 编辑 netplan 配置文件
sudo nano /etc/netplan/01-netcfg.yaml
```

写入如下内容（根据实际网口名称修改 `eth0`）：
```yaml
network:
  version: 2
  renderer: networkd
  ethernets:
    eth0:
      dhcp4: no
      addresses:
        - 192.168.1.5/24
```

应用配置：
```bash
sudo netplan apply
```

**验证网络连通性：**
```bash
# MID-360 默认 IP 是 192.168.1.3
ping 192.168.1.3
# 如果能 ping 通，说明物理连接正常
```

---

## 三、编译 livox_ros2_driver

> **核心原则：** `livox_ros2_driver` 必须在**独立的 ROS2 工作空间**中编译，不能和项目中的其他包（如 `gb_1w_patrol`）混在一起编译。项目中的 `Livox-SDK2` 不需要编译（它仅供 ros2 driver 的 `livox_sdk_vendor` 参考）。

### 3.1 清理潜在冲突

```bash
# 如果之前安装过 Livox-SDK2 到 /usr/local/lib，必须先删除！
# livox_ros2_driver 需要的是旧版 liblivox_sdk_static.a，两者会冲突
sudo rm -f /usr/local/lib/liblivox_lidar_sdk_static.a
sudo rm -f /usr/local/lib/liblivox_lidar_sdk_shared.so
sudo rm -f /usr/local/include/livox_lidar_*.h
```

### 3.2 创建独立工作空间并编译

```bash
# 1. 创建工作空间目录
mkdir -p ~/ws_livox/src
cd ~/ws_livox/src

# 2. 克隆 livox_ros2_driver（包含三个子包）
git clone https://github.com/Livox-SDK/livox_ros2_driver.git

# 3. 确认目录结构正确
# ~/ws_livox/src/livox_ros2_driver/   ← 这是仓库根目录
#   ├── livox_ros2_driver/            ← ROS2 驱动节点包
#   ├── livox_interfaces/             ← 自定义消息包
#   └── livox_sdk_vendor/             ← SDK 供应商包（自动拉取 Livox-SDK v2.3.1）

# 4. 检查依赖完整性
cd ~/ws_livox
rosdep update
rosdep install --from-paths src --ignore-src -r -y
# 如果 rosdep 报某些依赖找不到，可以忽略，关键依赖已手动安装

# 5. 编译（首次编译会从 GitHub 下载 Livox-SDK v2.3.1，需要网络）
source /opt/ros/humble/setup.bash
cd ~/ws_livox
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

# 如果网络不好，SDK 下载可能超时，可以多试几次或设置代理：
# colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --executor sequential
```

### 3.3 常见编译问题

| 问题 | 原因 | 解决方法 |
|------|------|----------|
| `livox_sdk not found` | livox_sdk_vendor 下载 SDK 失败 | 检查网络，删除 `build/livox_sdk_vendor` 后重试 |
| `/usr/local/lib/liblivox_sdk_static.a` 冲突 | 之前安装过 SDK2 | 执行 3.1 节的清理命令 |
| `PCL not found` | 缺少 PCL 库 | `sudo apt install libpcl-dev` |
| `apr-1 not found` | 缺少 APR 库 | `sudo apt install libapr1-dev` |
| 内存不足导致编译失败 | 编译线程过多 | 添加 `--parallel-workers 2` 限制并行数 |

---

## 四、配置 MID-360

### 4.1 获取雷达广播码 (Broadcast Code)

每台 MID-360 有一个唯一的 15 字符广播码，贴在雷达外壳 QR 码下方。

格式：`0TXXXXXXXXXXXXX`（例如 `0T9DFBC00401611`）

- 前 14 位：序列号
- 最后 1 位：附加码（MID-360 固定为 1）

### 4.2 修改配置文件

编辑配置文件：
```bash
nano ~/ws_livox/src/livox_ros2_driver/livox_ros2_driver/config/livox_lidar_config.json
```

**方式一：自动连接模式（推荐，适合单台雷达）**
```json
{
    "lidar_config": [
        {
            "broadcast_code": "0T9DFBC00401611",
            "enable_connect": false,
            "enable_fan": true,
            "return_mode": 0,
            "coordinate": 0,
            "imu_rate": 1,
            "extrinsic_parameter_source": 0
        }
    ],
    "timesync_config": {
        "enable_timesync": false,
        "device_name": "/dev/ttyUSB0",
        "comm_device_type": 0,
        "baudrate_index": 2,
        "parity_index": 0
    }
}
```
> 当所有 `enable_connect` 为 `false` 时，驱动会自动连接扫描到的所有雷达。

**方式二：指定连接模式（推荐，适合多台雷达）**
```json
{
    "lidar_config": [
        {
            "broadcast_code": "你的MID360实际广播码",
            "enable_connect": true,
            "enable_fan": true,
            "return_mode": 0,
            "coordinate": 0,
            "imu_rate": 1,
            "extrinsic_parameter_source": 0
        }
    ],
    "timesync_config": {
        "enable_timesync": false,
        "device_name": "/dev/ttyUSB0",
        "comm_device_type": 0,
        "baudrate_index": 2,
        "parity_index": 0
    }
}
```
> 将 `broadcast_code` 替换为你雷达上实际的广播码，把 `enable_connect` 设为 `true`。

### 4.3 配置参数说明

| 参数 | 可选值 | 说明 |
|------|--------|------|
| `return_mode` | `0` / `1` / `2` | 0=首次单回波, 1=最强单回波, 2=双回波 |
| `coordinate` | `0` / `1` | 0=笛卡尔坐标, 1=球坐标 |
| `imu_rate` | `0` / `1` | MID 系列不支持 IMU 频率调节, 设为 1 即可 |
| `enable_fan` | `true` / `false` | 是否启用散热风扇 |
| `extrinsic_parameter_source` | `0` / `1` | 0=禁用外部参数补偿, 1=启用（需先用 Livox Viewer 标定） |

---

## 五、运行驱动

### 5.1 启动 Livox 驱动（仅驱动，无界面）

```bash
# 1. 加载环境
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/setup.bash

# 2. 启动 MID-360 驱动
ros2 launch livox_ros2_driver livox_lidar_launch.py
```

### 5.2 启动驱动 + RViz2 可视化

```bash
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/setup.bash

ros2 launch livox_ros2_driver livox_lidar_rviz_launch.py
```

### 5.3 验证驱动是否正常工作

**检查话题是否发布：**
```bash
source /opt/ros/humble/setup.bash

# 查看所有话题
ros2 topic list
# 应该能看到:
#   /livox/lidar          ← PointCloud2 点云数据
#   /livox/imu            ← IMU 数据
#   /parameter_events
#   /rosout

# 查看点云发布频率
ros2 topic hz /livox/lidar
# MID-360 默认约 10Hz

# 查看点云数据内容
ros2 topic echo /livox/lidar --no-arr --once
# 应该能看到 x, y, z, intensity, tag, line 字段
```

**检查节点是否正常运行：**
```bash
ros2 node list
# 应该能看到: /livox_lidar_publisher

ros2 node info /livox_lidar_publisher
# 查看节点详细信息和订阅/发布关系
```

---

## 六、集成到 GB-1W 巡检系统

### 6.1 编译项目工作空间

由于 `livox_ros2_driver` 在独立工作空间 `~/ws_livox` 中，项目的 `gb_1w_patrol` 需要能引用到它：

```bash
# 方式一：分别 source 两个工作空间（推荐）
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/setup.bash
source ~/gb_1w_ws/install/setup.bash

# 启动巡检系统（会自动启动 MID-360）
ros2 launch gb_1w_patrol patrol_bringup.launch.py
```

`sensors.launch.py` 会自动通过 `FindPackageShare("livox_ros2_driver")` 找到并启动 Livox 驱动。

### 6.2 调整点云话题名称（如需要）

GB-1W 的 Nav2 代价地图默认订阅 `/livox/lidar` 话题，如果你需要修改话题名：

- **Livox 驱动侧：** 在 `livox_lidar_launch.py` 中修改 `frame_id` 参数
- **Nav2 侧：** 在 `nav2_params.yaml` 的 `obstacle_layer` 配置中修改 `topic` 字段

当前 `nav2_params.yaml` 中配置：
```yaml
obstacle_layer:
  plugin: "nav2_costmap_2d::ObstacleLayer"
  observation_sources: laser_scan_sensor
  laser_scan_sensor:
    topic: /livox/lidar          # ← 点云话题
    sensor_frame: livox_frame    # ← 雷达坐标系
    ...
```

---

## 七、快速排错清单

| 现象 | 检查项 |
|------|--------|
| 驱动启动后看不到任何雷达 | ① 网络 IP 是否正确 (`ip addr` 查看) ② ping 192.168.1.3 是否通 ③ 雷达是否上电（绿灯常亮） |
| `ros2 topic list` 没有 `/livox/lidar` | ① 查看终端输出的日志 ② 检查 broadcast_code 是否正确 ③ 检查雷达是否已被其他程序占用 |
| 点云数据是空的 | ① 检查雷达前方是否有遮挡 ② `ros2 topic echo` 查看数据是否为空 ③ 检查 `return_mode` 设置 |
| 编译时 `livox_sdk` 找不到 | ① 删除 `build/` 和 `install/` 重编译 ② 检查网络是否能访问 GitHub |
| RViz2 中看不到点云 | ① Fixed Frame 设为 `livox_frame` ② 添加 PointCloud2 话题 `/livox/lidar` ③ 检查 RViz 视角 |

---

## 八、关键文件路径速查

| 文件 | 路径 |
|------|------|
| Livox 工作空间 | `~/ws_livox/` |
| ROS2 驱动源码 | `~/ws_livox/src/livox_ros2_driver/` |
| 雷达配置文件 | `~/ws_livox/src/livox_ros2_driver/livox_ros2_driver/config/livox_lidar_config.json` |
| 启动文件 | `~/ws_livox/src/livox_ros2_driver/livox_ros2_driver/launch/livox_lidar_launch.py` |
| 点云话题 | `/livox/lidar` (sensor_msgs/PointCloud2) |
| IMU 话题 | `/livox/imu` (sensor_msgs/Imu) |
| 雷达坐标系 | `livox_frame` |
| GB-1W 传感器启动 | `gb_1w_patrol/launch/sensors.launch.py` |
| GB-1W Nav2 配置 | `gb_1w_patrol/config/nav2_params.yaml` |
