# 2025RMU IFR 仿真平台

RoboMaster RMU 赛事用的哨兵仿真环境：小车模型、Gazebo 场地、Nav2 导航栈，以及 SLAM Gmapping 建图。

**当前状态**：Gazebo 仿真 + Nav2 导航已跑通（建图、规划、控制、到点全部正常）。SLAM Gmapping 源码在仓库里，但未编译。

---

## 项目结构

```
2025RMU_IFR_SIMULATION/
├── src/
│   ├── my_robot_description/     ★ 机器人模型 + 仿真 + 导航
│   │   ├── launch/
│   │   │   ├── nav2_sim_launch.py   ★ 主启动文件（Gazebo + 机器人 + Nav2 + RViz）
│   │   │   └── gazebo_launch.py       原始启动文件，依赖 turtlebot3_navigation2，跑不起来
│   │   ├── config/
│   │   │   ├── nav2_params.yaml     ★ 当前使用的 Nav2 参数
│   │   │   └── navigation.yaml        原始空模板，未被引用
│   │   ├── maps/
│   │   │   ├── 7v7map.pgm / .yaml   ★ 默认地图（704×928 @0.05 = 35.2×46.4 m）
│   │   │   └── 7v7map.png             地图预览
│   │   ├── rviz/nav2_demo.rviz      ★ RViz 配置
│   │   ├── urdf/xacro/gazebo/         机器人模型
│   │   ├── world/2023_v_4_1.world     7v7 场地世界
│   │   └── meshes/base_link.stl       场地模型
│   └── slam_gmapping/                  SLAM 建图（openslam_gmapping + ROS2 封装）
├── build.bash                     一键构建脚本
└── README.md
```

---

## 环境要求

| 项 | 版本 |
|---|---|
| OS | Ubuntu 22.04 |
| ROS 2 | **Humble** |
| 仿真器 | Gazebo Classic 11（`gzserver` / `gzclient`） |
| 可视化 | RViz2 + `nav2_rviz_plugins` |


### 安装依赖

从零开始（Ubuntu 22.04）：

```bash
# 1. ROS 2 Humble 桌面版（已装可跳过）
sudo apt install -y ros-humble-desktop

# 2. 导航栈（含行为树）
sudo apt install -y ros-humble-navigation2

# 3. Gazebo Classic
sudo apt install -y ros-humble-gazebo-ros-pkgs
```

增量约 180 MB（navigation2 52 MB + gazebo 128 MB）。

### 行为树不用单独装

上面第 2 步会自动带上：

```
ros-humble-nav2-bt-navigator       BT Navigator 节点
ros-humble-nav2-behavior-tree      行为树节点库
ros-humble-behaviortree-cpp-v3     BehaviorTree.CPP 3.8.7
```

改行为树只是编辑 XML 文件，想看树结构需要 [Groot](https://github.com/BehaviorTree/Groot)，可选。

### 验证装齐了没

```bash
gzserver --version
ros2 pkg list | grep -E "^nav2_bt_navigator$|^nav2_amcl$|^gazebo_ros$"
ros2 pkg list | grep behaviortree
```

三条都有输出才算齐。

### 常见缺包报错

| 报错 | 缺什么 |
|---|---|
| `gzserver: command not found` | `ros-humble-gazebo-ros-pkgs` |
| `package 'nav2_amcl' not found` | `ros-humble-navigation2` |
| `package 'nav2_bt_navigator' not found` | 同上 |
| `Failed to load plugin libgazebo_ros_diff_drive.so` | `ros-humble-gazebo-plugins`（含在 gazebo-ros-pkgs 里） |

---

## 构建

```bash
cd ~/ifr_sim_ws/2025RMU_IFR_SIMULATION

source /opt/ros/humble/setup.bash
colcon build --packages-select my_robot_description
source install/setup.bash
```

或用 `build.bash`（注意里面 `BUILD_DIR` / `INSTALL_DIR` 是硬编码的绝对路径，先确认和你机器一致）：

```bash
bash build.bash
```

构建使用 `--symlink-install`，因此**修改 `launch/` / `config/` / `urdf/` 下的文件后无需重新编译**即可生效。

> `src/slam_gmapping` 在当前环境里**没有编译**。需要时单独构建：
> `colcon build --packages-select openslam_gmapping slam_gmapping`

---

## 启动

```bash
ros2 launch my_robot_description nav2_sim_launch.py
```

约 20 秒后，Gazebo 窗口和 RViz 一起出来。RViz 里应该能看到：

- 灰色 7v7 场地地图
- 红色激光点云
- 白色机器人模型

工具栏选 **Nav2 Goal**，在地图上点目标、拖出朝向，绿线出现后车就会开过去。

**初始位姿已自动设置**（`amcl.set_initial_pose: true`，位置 `(7.0, 4.0)`），不需要手动点 2D Pose Estimate。

### 启动前自动清理残留

如果上一次的 `gzserver` 没退干净，新的 `spawn_entity` 会连到旧的那个 master（UDP 11345），结果是：

- 机器人出现在上一轮的位置，而不是 `(7,4)`
- 两套 Nav2 同时跑，抢同一批话题和 TF
- costmap 不发布、目标点卡住、机器人乱跑

`nav2_sim_launch.py` 内置了清理逻辑（`cleanup:=true`）：

- 扫描 `/proc/*/cmdline` 找残留进程并 `SIGKILL`
- **不用 `pkill -f`**，因为 pkill 会匹配到它自己的命令行，导致一个都杀不掉
- 保护自己和所有祖先进程，不会误杀正在执行的 launch

日志里能看到：

```
[cleanup] 杀掉 pid=52926  gzserver --verbose ...
[cleanup] 清理完成，共 9 个
```

### launch 参数

```bash
ros2 launch my_robot_description nav2_sim_launch.py [参数]
```

| 参数 | 默认值 | 说明 |
|---|---|---|
| `cleanup` | `true` | 启动前杀掉上一轮残留的 gzserver / nav2 节点 |
| `gui` | `true` | 是否打开 Gazebo 图形窗口 |
| `rviz` | `true` | 是否打开 RViz |
| `map` | `maps/7v7map.yaml` | 地图文件绝对路径 |

```bash
ros2 launch my_robot_description nav2_sim_launch.py gui:=false              # 只开 RViz
ros2 launch my_robot_description nav2_sim_launch.py rviz:=false             # 只开 Gazebo
ros2 launch my_robot_description nav2_sim_launch.py gui:=false rviz:=false  # 全无头（远程调试）
ros2 launch my_robot_description nav2_sim_launch.py cleanup:=false          # 不清理残留
```

### SLAM 建图（需先编译 slam_gmapping）

```bash
ros2 launch slam_gmapping slam_gmapping.launch.py
```

订阅 `/scan`，发布 `/map`、`/map_metadata`、`/entropy`。依赖 TF 正常。

---

## 关键文件

| 文件 | 说明 |
|---|---|
| `my_robot_description/launch/nav2_sim_launch.py` | Gazebo + 机器人 + Nav2 + RViz 主启动文件 |
| `my_robot_description/config/nav2_params.yaml` | Nav2 参数 |
| `my_robot_description/maps/7v7map.yaml` | 默认地图 |
| `my_robot_description/world/2023_v_4_1.world` | Gazebo 世界文件 |
| `my_robot_description/rviz/nav2_demo.rviz` | RViz 配置 |
| `my_robot_description/launch/gazebo_launch.py` | 原始启动文件，**跑不起来**，保留供对照 |
| `my_robot_description/config/navigation.yaml` | 原始空模板，**未被引用**，保留供对照 |

---

## 机器人参数

| 项 | 值 | 来源 |
|---|---|---|
| 车体尺寸 | 0.25 × 0.16 × 0.05 m | URDF `base_link` |
| 轮距 / 轮径 | 0.180 / 0.05 m | `my_robot_control.xacro` |
| 驱动方式 | 差速 | `libgazebo_ros_diff_drive.so` |
| 本体坐标系 | `base_footprint`（与 `base_link` 重合） | URDF |
| 雷达 | `/scan`，360°，0.12–12.0 m，40 Hz，frame=`laser_link` | `my_robot_with_laser_gazebo.xacro` |
| 出生点 | `(7.0, 4.0)` | launch 的 `-x 7 -y 4` |

---

### Nav2 关键参数

| 参数 | 值 | 为什么 |
|---|---|---|
| `amcl.scan_topic` | `scan` | 雷达话题 |
| `amcl.laser_min_range` | `0.25` | 滤掉自击 |
| `amcl.set_initial_pose` | `true` | 启动即有初始位姿，否则 `map→odom` 不发布 |
| `amcl.initial_pose` | `(7.0, 4.0, 0)` | 与出生点一致 |
| `*.robot_base_frame` | `base_footprint` | URDF 里的本体坐标系 |
| `*.robot_radius` | `0.15` | 车体外接圆 √(0.125²+0.08²)≈0.148 |
| `*.inflation_radius` | `0.25` | 半径 ×1.55 |
| `FollowPath.max_vel_x` | `0.5` | 差速小车 |

---