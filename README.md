# 2025RMU IFR 仿真平台

RoboMaster RMU 赛事用的哨兵仿真环境：小车模型、Gazebo 场地、Nav2 导航栈，以及 SLAM Gmapping 建图。

**当前状态**：仿真、导航、建图三条线都已跑通。建图用 `slam_toolbox`（`slam.launch.py`），边走边出图，存成 yaml 后可以拿去导航。仓库里那套 `slam_gmapping` 是旧方案，跑不起来，已弃用。

---

## 项目结构

```
2025RMU_IFR_SIMULATION/
├── src/
│   ├── my_robot_description/     ★ 机器人模型 + 仿真 + 导航
│   │   ├── launch/
│   │   │   ├── sim.launch.py        ★ 只起仿真（Gazebo + 机器人）
│   │   │   ├── nav2.launch.py       ★ 只起导航（静态地图）
│   │   │   ├── slam.launch.py       ★ 只起建图（slam_toolbox）
│   │   │   ├── nav2_sim_launch.py     早期三合一启动文件，仍可用
│   │   │   └── gazebo_launch.py       原始启动文件，依赖 turtlebot3_navigation2，跑不起来
│   │   ├── config/
│   │   │   ├── nav2_params.yaml     ★ Nav2 参数
│   │   │   ├── slam_params.yaml     ★ slam_toolbox 参数
│   │   │   └── navigation.yaml        原始空模板，未被引用
│   │   ├── maps/
│   │   │   ├── 7v7map.pgm / .yaml   ★ 默认地图（704×928 @0.05 = 35.2×46.4 m）
│   │   │   └── 7v7map.png             地图预览
│   │   ├── rviz/nav2_demo.rviz      ★ RViz 配置
│   │   ├── urdf/xacro/gazebo/         机器人模型
│   │   ├── world/2023_v_4_1.world     7v7 场地世界
│   │   └── meshes/base_link.stl       场地模型
│   └── slam_gmapping/                  旧版 GMapping（已弃用，建图改用 slam_toolbox）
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

构建使用 `--symlink-install`：**修改** `launch/` / `config/` / `maps/` / `urdf/` 里已有的文件后无需重新编译；但**新增**文件（比如新的 launch 或新的地图）需要 `colcon build` 一次，才会在 `install/` 里建立符号链接。

> `src/slam_gmapping`（旧版 GMapping）**没有编译，也不再使用**——建图已改用 `slam_toolbox`。留着仅作参考。

---

## 启动

仿真和导航拆成了两个文件，**开两个终端，先仿真后导航**：

```bash
# 终端 1：起仿真
ros2 launch my_robot_description sim.launch.py

# 终端 2：等 Gazebo 起来后再起导航
ros2 launch my_robot_description nav2.launch.py
```

RViz 里应该能看到：

- 灰色 7v7 场地地图
- 红色激光点云
- 白色机器人模型

工具栏选 **Nav2 Goal**，在地图上点目标、拖出朝向，绿线出现后车就会开过去。

**初始位姿已自动设置**（`amcl.set_initial_pose: true`，位置 `(7.0, 4.0)`），不需要手动点 2D Pose Estimate。

> 顺序不能反。先起 nav2 的话，没有 `/clock`、`/scan`、TF，导航节点会一直报超时。
> 想一条命令跑全套，仍可以用早期的 `nav2_sim_launch.py`。

### 启动前自动清理残留

如果上一次的 `gzserver` 没退干净，新的 `spawn_entity` 会连到旧的那个 master（UDP 11345），结果是：

- 机器人出现在上一轮的位置，而不是 `(7,4)`
- 两套 Nav2 同时跑，抢同一批话题和 TF

三个 launch 文件都内置了清理逻辑（`cleanup:=true`），而且**各管各的**——`sim` 只清仿真层，`nav2` 只清导航层，`slam` 只清建图层。重启导航不会把 Gazebo 弄挂。

清理的做法是：

- 扫描 `/proc/*/cmdline` 找残留进程并 `SIGKILL`
- **不用 `pkill -f`**，因为 pkill 会匹配到它自己的命令行，导致一个都杀不掉
- 保护自己和所有祖先进程，不会误杀正在执行的 launch

日志里能看到：

```
[cleanup] 杀掉 pid=52926  gzserver --verbose ...
[cleanup] 清理完成，共 9 个
```

### launch 参数

| 文件 | 参数 | 默认值 | 说明 |
|---|---|---|---|
| `sim.launch.py` | `gui` | `true` | 是否打开 Gazebo 窗口 |
| | `cleanup` | `true` | 清理仿真层残留 |
| `nav2.launch.py` | `map` | `maps/7v7map.yaml` | 地图 yaml 的绝对路径 |
| | `rviz` | `true` | 是否打开 RViz |
| | `use_sim_time` | `true` | 上实车要设 `false` |
| | `cleanup` | `true` | 清理导航层残留 |
| `slam.launch.py` | `rviz` | `true` | 是否打开 RViz |
| | `cleanup` | `true` | 清理建图层残留 |

```bash
ros2 launch my_robot_description sim.launch.py gui:=false      # 无头仿真
ros2 launch my_robot_description nav2.launch.py rviz:=false    # 不起 RViz
```

**换地图**用 `map:=` 给绝对路径：

```bash
ros2 launch my_robot_description nav2.launch.py \
  map:=/home/teresa/ifr_sim_ws/2025RMU_IFR_SIMULATION/src/my_robot_description/maps/my_map.yaml
```

也可以直接改 `nav2.launch.py` 里的 `default_map`，重启导航即生效，**不用重新编译**。

### 建图（slam_toolbox）

```bash
# 终端 1：起仿真
ros2 launch my_robot_description sim.launch.py

# 终端 2：起建图
ros2 launch my_robot_description slam.launch.py

# 终端 3：遥控把场地走一遍
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 走完存图（存进包的 maps 目录）
cd ~/ifr_sim_ws/2025RMU_IFR_SIMULATION/src/my_robot_description/maps
ros2 run nav2_map_server map_saver_cli -f my_map --ros-args -p use_sim_time:=true
```

存完图，**关掉仿真重新起**，再用这张图跑导航：

```bash
ros2 launch my_robot_description nav2.launch.py \
  map:=/home/teresa/ifr_sim_ws/2025RMU_IFR_SIMULATION/src/my_robot_description/maps/my_map.yaml
```

三个注意点：

- `slam.launch.py` 和 `nav2.launch.py` **不能同时开** —— 两者都发 `map→odom`，会互相打架。起 nav2 时 `cleanup` 会自动把 slam 清掉。
- **存完图要重启仿真**。车在走的过程中已经离开出生点，而 `amcl.initial_pose` 固定是 `(7,4)`；不重启就直接切导航，AMCL 会从错误的位置开始算。
- 走太快地图会扭曲，慢一点。建图模式下全局规划只认已探索区域，目标点要先近后远。

---

## 关键文件

| 文件 | 说明 |
|---|---|
| `my_robot_description/launch/sim.launch.py` | 只起仿真（Gazebo + 机器人） |
| `my_robot_description/launch/nav2.launch.py` | 只起导航（静态地图） |
| `my_robot_description/launch/slam.launch.py` | 只起建图（slam_toolbox） |
| `my_robot_description/launch/nav2_sim_launch.py` | 早期三合一启动文件，仍可用 |
| `my_robot_description/config/nav2_params.yaml` | Nav2 参数 |
| `my_robot_description/config/slam_params.yaml` | slam_toolbox 参数 |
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
| `amcl.alpha1~5` | `0.02` | 仿真里程计几乎无噪声，官方默认 0.2 会让粒子发散 |
| `amcl.z_rand` | `0.1` | 官方默认 0.5，一半概率分给随机噪声，转弯时拉不回来 |
| `amcl.z_hit` | `0.8` | 加强"打对了"的权重 |
| `amcl.max_beams` | `180` | 360 线用一半，特征更足 |
| `amcl.update_min_a` | `0.1` | 转 5.7° 就修正一次 |

---