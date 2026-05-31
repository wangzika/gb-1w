# GB-1W 巡检机器狗 — 代码开发进度文档

> 最后更新：2026-05-31  
> 仓库地址：https://gitee.com/robot1423/gb-1w  
> 分支：ROS2-gzm

---

## 1. 项目概述

基于 GENISOM GB-1W（ZSL-1W）轮式四足机器狗，构建 ROS2 Navigation2 多点路径巡检系统。具备自主导航、定点巡检、键盘遥控、安全监控等功能。

机器人规格：
- 型号：GENISOM ZSL-1W（轮式四足）
- 重量：约 14.7 kg
- 关节：4 腿 × 4 关节 = 16 个旋转关节
- 传感器：Livox LiDAR + RGB-D 摄像头 + IMU
- 运行平台：Ubuntu 22.04 + ROS2 Humble

---

## 2. 整体架构

```
┌──────────────────────────────────────────────────────────────────┐
│                        gb-1w 项目代码                             │
├──────────────────────────────────────────────────────────────────┤
│  Livox-SDK2/          ← 览沃 LiDAR C++ SDK（第三方，不改）        │
│  livox_ros2_driver/   ← 览沃 ROS2 驱动（第三方，不改）            │
│  genisom_l1_sdk/      ← 机器人控制 SDK（第三方，不改）            │
│  genisom_model/       ← URDF 模型（第三方，不改）                 │
│  genisom_vln/         ← VLN 导航框架（第三方，不改）              │
│  gb_1w_patrol/        ← 🆕 巡检系统（本次开发）                   │
│  docs/                ← 🆕 编译与配置说明文档                     │
│  ~/ws_livox/          ← 🆕 livox_ros2_driver 独立工作空间         │
│  ~/ws_slam/           ← 🆕 FAST-LIO2 + livox_ros_driver2 工作空间 │
└──────────────────────────────────────────────────────────────────┘
```

### 里程计方案

| 方案 | 数据来源 | 精度 | 用途 |
|------|---------|------|------|
| odom_bridge（默认） | 机器人 SDK → HighLevelRobotState | 低（编码器推算） | 快速启动，无需额外编译 |
| FAST-LIO2（可选） | MID-360 LiDAR + IMU 紧耦合 | 高（厘米级） | SLAM 建图、高精度导航 |

---

## 3. 开发进度总览

| 模块 | 状态 | 完成度 | 说明 |
|------|------|--------|------|
| 包结构 & 构建系统 | ✅ 已完成 | 100% | package.xml, setup.py, CMakeLists.txt |
| 状态机 (FSM) | ✅ 已完成 | 100% | 10 状态 / 18 事件 / 完整转换表 |
| 路径点管理器 | ✅ 已完成 | 100% | YAML 加载/验证/查询 |
| cmd_vel 桥接 | ✅ 已完成 | 100% | Twist→HighLevelCmd + 看门狗 |
| odom 桥接 | ✅ 已完成 | 100% | HighLevelRobotState→/odom+/tf（可被 FAST-LIO2 替代） |
| 安全监控 | ✅ 已完成 | 100% | 心跳/电池/急停 |
| 巡检节点 | ✅ 已完成 | 100% | 360°旋转/拍照/传感器快照 |
| 键盘遥控 | ✅ 已完成 | 100% | WASD 无线遥控 + 姿态控制 |
| 巡检主控 | ✅ 已完成 | 100% | FSM + Nav2 BasicNavigator |
| Nav2 配置 | ✅ 已完成 | 100% | 规划器/控制器/AMCL/Costmap |
| 启动文件 | ✅ 已完成 | 100% | 4 个 launch 文件 + 总启动 |
| FAST-LIO2 集成 | ✅ 已完成 | 100% | launch 层条件启停，零侵入节点代码 |
| Livox 编译说明 | ✅ 已完成 | 100% | MID-360 驱动编译运行完整指南 |
| FAST-LIO2 编译说明 | ✅ 已完成 | 100% | FAST-LIO2 + livox_ros_driver2 编译运行指南 |
| 单元测试 | ✅ 已完成 | 35 个测试全部通过 | 状态机(19) + 路径点(10) + 桥接(6) |
| 路径点配置 | ✅ 已完成 | 模板已生成 | 5 个路径点示例 |
| 实机部署 | 🔲 待进行 | 0% | 需在 Ubuntu 22.04 + ROS2 Humble 上构建 |
| 建图 | 🔲 待进行 | 0% | 需遥控机器狗在环境中建图（FAST-LIO2 已就绪） |
| 实机巡检测试 | 🔲 待进行 | 0% | 需加载地图 + 路径点实测 |

---

## 4. 代码文件清单

### 4.1 `gb_1w_patrol/` 包结构（28 个文件，3643 行）

```
gb_1w_patrol/
├── .gitignore
├── CMakeLists.txt                          # ament_cmake 构建
├── package.xml                             # ROS2 包清单
├── setup.py                                # Python 安装 + 6个可执行入口
├── setup.cfg
│
├── config/
│   ├── patrol_waypoints.yaml               # 巡检路径点（5点模板）
│   ├── patrol_params.yaml                  # 系统运行参数
│   └── nav2_params.yaml                    # Nav2 全套参数（计划器/控制器/AMCL/Costmap）
│
├── launch/
│   ├── patrol_bringup.launch.py            # 🚀 总启动文件（时序编排，10秒逐步启动）
│   ├── navigation.launch.py                # Nav2 栈启动（map_server+AMCL+planner+controller+BT）
│   ├── bridges.launch.py                   # 桥接节点启动
│   └── sensors.launch.py                   # 传感器驱动（引用现有 Livox）
│
├── gb_1w_patrol/
│   ├── __init__.py
│   ├── patrol_enums.py                     # PatrolState(10状态) + PatrolEvent(18事件) + ControlMode
│   ├── patrol_state_machine.py             # 🧠 FSM 核心（转换表 + 回调注册 + 触发机制）
│   ├── waypoint_manager.py                 # YAML loader + 数据类 + 校验 + 查询
│   ├── patrol_controller_node.py           # 🎯 主控节点（FSM驱动 + Nav2 Action Client）
│   ├── cmd_vel_bridge_node.py              # Nav2 /cmd_vel → /highlevel_cmd 桥接 + 看门狗
│   ├── odom_bridge_node.py                 # /highlevel_robotstate → /odom + /tf 桥接
│   ├── inspection_node.py                  # 360°旋转拍照 + 传感器快照 + 自定义动作
│   ├── inspection_logger.py                # 结构化日志（PNG + JSON）到磁盘
│   ├── safety_monitor_node.py              # 心跳超时/电池低电/外部急停检测
│   └── keyboard_teleop_node.py             # ⌨️ SSH无线键盘遥控（WASD+QE+姿态+调速）
│
├── resource/
│   └── gb_1w_patrol                        # ament 资源标记
│
└── test/
    ├── __init__.py
    ├── test_state_machine.py               # 19 个 FSM 测试 ✅
    ├── test_waypoint_manager.py            # 10 个路径点管理器测试 ✅
    └── test_cmd_vel_bridge.py              # 6 个速度限制测试 ✅
```

---

## 5. 功能模块详情

### 5.1 有限状态机（FSM）

| 状态 | 说明 | 进入条件 |
|------|------|---------|
| IDLE | 空闲，等待指令 | 初始/巡检完成/错误清除/手动退出 |
| LOADING | 加载路径点配置 | START 事件 |
| MOVING | 导航中（Nav2 goToPose） | 加载成功/巡检完成/重试 |
| ARRIVED | 到达路径点 | GOAL_REACHED 事件 |
| INSPECTING | 执行巡检动作 | GOAL_REACHED（有巡检配置时） |
| RETRY | 重试当前路径点 | TIMEOUT 事件 |
| RETURNING | 返航（低电量/故障） | LOW_BATTERY / FAULT 事件 |
| ERROR | 错误状态 | 急停/加载失败/最大重试 |
| PAUSED | 暂停 | PAUSE 事件 |
| MANUAL | 手动键盘遥控 | MANUAL_ENTER 事件 |

### 5.2 巡检动作

每个路径点支持以下巡检动作：

| 动作 | 说明 | 参数 |
|------|------|------|
| 360° 旋转 | 原地旋转观察周围 | `rotate_360`, `rotate_duration` |
| 拍照 | 旋转过程中均匀抓图 | `capture_images`, `image_count` |
| 停留 | 到达后暂停观察 | `dwell_time` |
| 传感器快照 | 记录 IMU/位置/电量/速度 | `log_sensors` |
| 自定义动作 | 扩展预留 | `extra_actions` |

### 5.3 键盘遥控

通过 SSH 无线遥控，无需物理遥控器：

```
W/S/A/D  → 前进/后退/左平移/右平移
Q/E      → 左转/右转
SPACE    → 停止
1/2/0    → 站立/趴下/急停
+/-      → 加速/减速（0.1x ~ 3.0x）
```

### 5.4 安全机制

| 机制 | 触发条件 | 动作 |
|------|---------|------|
| 心跳检测 | 2秒无 robot state | 急停（control_mode=0） |
| 电池警告 | < 30% | 日志警告 |
| 自动返航 | < 20% | 取消任务，导航回起点 |
| 紧急停机 | < 10% 或外部信号 | 阻尼模式，所有电机释放 |
| 看门狗 | 0.5秒无 cmd_vel | 自动发送零速停止 |

### 5.5 Nav2 导航栈配置

| 组件 | 插件 | 关键参数 |
|------|------|---------|
| 全局规划器 | NavfnPlanner | 允许未知区域，A* 模式 |
| 本地控制器 | RegulatedPurePursuit | desired_vel=0.3m/s, lookahead=0.6m |
| 定位 | AMCL | 差分模型, 2000粒子, likelihood_field |
| 全局成本图 | Static + Obstacle + Inflation | 0.35m半径, 0.05m分辨率 |
| 局部成本图 | Obstacle + Inflation | 4m×4m滚动窗口 |
| 障碍物检测 | Livox LiDAR PointCloud2 | 0.1~1.5m高度, 5m范围 |

---

## 6. 接口规范

### 6.1 输入话题（订阅）

| 话题 | 消息类型 | 来源 | 用途 |
|------|---------|------|------|
| `/cmd_vel` | `geometry_msgs/Twist` | Nav2 | 速度指令 |
| `/highlevel_robotstate` | `mc_sdk_msg/HighLevelRobotState` | mc_sdk_bridge | 机器人状态 |
| `/patrol/cmd` | `std_msgs/String` | 外部/CLI | 巡检指令 |
| `/patrol/emergency_stop` | `std_msgs/Bool` | 外部 | 急停信号 |
| `/image_raw/compressed` | `sensor_msgs/CompressedImage` | 摄像头 | 巡检拍照 |

### 6.2 输出话题（发布）

| 话题 | 消息类型 | 消费者 | 用途 |
|------|---------|------|------|
| `/highlevel_cmd` | `mc_sdk_msg/HighLevelCmd` | mc_sdk_bridge→机器人 | 运动控制 |
| `/odom` | `nav_msgs/Odometry` | Nav2(AMCL) | 里程计 |
| `/tf` | `tf2_msgs/TFMessage` | Nav2 | odom→base_link |
| `/patrol/state` | `std_msgs/String` | 外部监控 | 巡检状态 |
| `/patrol/safety_status` | `std_msgs/String` | 外部监控 | 安全状态 |

### 6.3 巡检指令集

```bash
# 串口命令行控制（通过 /patrol/cmd 话题）
"start"        # 开始巡检
"pause"        # 暂停
"resume"       # 恢复
"abort"        # 中止（回 IDLE）
"stop"         # 同上
"manual"       # 切入手动键盘遥控
"exit_manual"  # 退出手动模式
```

---

## 7. 使用说明

### 7.1 环境要求

- Ubuntu 22.04
- ROS2 Humble
- Nav2 已安装（`ros-humble-navigation2`）
- Python 3.10+
- `pyyaml`, `opencv-python` (可选，拍照功能需要)
- 现有 mc_sdk_bridge + Livox 驱动已构建

### 7.2 构建

```bash
cd gb-1w
colcon build --packages-select gb_1w_patrol
source install/setup.bash
```

### 7.3 运行

```bash
# 一键启动全系统（包含 Nav2 + 传感器 + 巡检）
ros2 launch gb_1w_patrol patrol_bringup.launch.py \
    map_file:=/path/to/map.yaml \
    waypoints_file:=/path/to/patrol_waypoints.yaml

# 另一个终端：键盘遥控
ros2 run gb_1w_patrol keyboard_teleop_node

# 发送巡检指令
ros2 topic pub /patrol/cmd std_msgs/String "data: 'start'"
```

### 7.4 自定义路径点

编辑 `config/patrol_waypoints.yaml`：

```yaml
waypoints:
  - id: 1
    name: "充电站"
    pose: { x: 0.0, y: 0.0, z: 0.0, yaw: 0.0 }
    inspection:
      enabled: false    # 起点不巡检

  - id: 2
    name: "检查点A"
    pose: { x: 5.0, y: 3.0, z: 0.0, yaw: 1.57 }
    inspection:
      enabled: true
      rotate_360: true
      rotate_duration: 15.0
      capture_images: true
      image_count: 8
      dwell_time: 5.0
      log_sensors: ["imu", "battery", "position"]
```

---

## 8. 测试结果

### 单元测试（35/35 通过 ✅）

```
test_state_machine.py      ................... 19 passed
test_waypoint_manager.py   ..........          10 passed
test_cmd_vel_bridge.py     ......               6 passed
─────────────────────────────────────────────────────
Total: 35 tests passed, 0 failed
```

---

## 9. 待完成工作

| 任务 | 优先级 | 预计工时 | 说明 |
|------|--------|---------|------|
| 实机构建部署 | 🔴 高 | 0.5天 | 在 Ubuntu 22.04 上 colcon build，解决编译依赖 |
| 环境建图 | 🔴 高 | 1天 | 遥控机器狗用 SLAM 建立占用栅格地图 |
| 实机巡检验证 | 🔴 高 | 1天 | 加载地图，设置路径点，执行完整巡检流程 |
| 电池数据对接 | 🟡 中 | 0.5天 | mc_sdk_bridge 需将 `getBatteryPower()` 填入 reserved_uint 字段，或新建独立电池话题 |
| ROS2 集成测试 | 🟡 中 | 1天 | 用 `ros2 bag` 回放数据，验证各节点功能 |
| Gazebo 仿真 | 🟢 低 | 2天 | 用 ZSL-1W URDF + Gazebo 建立仿真环境 |
| Web 监控面板 | 🟢 低 | 3天 | 实时显示巡检状态、位置、图像 |
| 路径点在线编辑 | 🟢 低 | 2天 | RViz 插件或 Web 界面动态编辑路径点 |
| AI 异常检测 | 🟢 低 | 5天 | 巡检图像自动异常检测（如指示灯状态、设备外观） |

---

## 10. 文件统计

| 类型 | 文件数 | 代码行数 |
|------|--------|---------|
| Python 节点 | 9 | ~1800 |
| Python 测试 | 3 | ~330 |
| YAML 配置 | 3 | ~580 |
| Launch 文件 | 4 | ~330 |
| 构建文件 | 5 | ~100 |
| 资源/其他 | 4 | ~553 |
| 编译说明文档 | 2 | ~600 |
| **总计** | **30** | **~4293** |

---

## 11. 变更记录

| 日期 | 版本 | 变更内容 |
|------|------|---------|
| 2026-05-31 | v0.1.1 | **FAST-LIO2 集成：** launch 层条件启停（sensors/bridges/patrol_bringup），odom_bridge 可选禁用，零侵入节点代码。**新增文档：** Livox MID-360 编译运行指南、FAST-LIO2 编译运行指南 |
| 2026-05-30 | v0.1.0 | 初始版本：完整巡检系统框架，35 个单元测试通过，推送至 Gitee ROS2-gzm 分支 |
