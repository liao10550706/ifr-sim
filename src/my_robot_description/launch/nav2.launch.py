"""
nav2.launch.py —— 只启动 Nav2 导航栈（静态地图模式）

不含 Gazebo。需要【先】用 sim.launch.py 把仿真跑起来，否则：
  · 没有 /clock，所有节点 use_sim_time 下 now() 卡在 0
  · 没有 /scan、/odom、TF，定位和规划都起不来

典型用法（两个终端）：
  终端 1:  ros2 launch my_robot_description sim.launch.py
  终端 2:  ros2 launch my_robot_description nav2.launch.py

参数：
  map:=<path>        换地图（默认 7v7map.yaml）
  rviz:=false        不起 RViz
  use_sim_time:=true 对应仿真；上实车要设 false
  cleanup:=false     不清理上一轮的 Nav2 残留
"""

import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# 本文件只清理【导航层】的残留，绝不碰 gzserver。
_NAV2_PATTERNS = [
    '/lib/nav2_amcl/amcl',
    '/lib/nav2_map_server/map_server',
    '/lib/nav2_controller/controller_server',
    '/lib/nav2_planner/planner_server',
    '/lib/nav2_bt_navigator/bt_navigator',
    '/lib/nav2_behaviors/behavior_server',
    '/lib/nav2_lifecycle_manager/lifecycle_manager',
    '/lib/slam_toolbox/',
    '/lib/rviz2/rviz2',
]


def _find_stale():
    """扫 /proc 找残留。不用 pkill，因为它会匹配到自己的命令行。"""
    mypid = os.getpid()
    ancestors = set()
    pid = mypid
    for _ in range(10):
        ancestors.add(pid)
        try:
            with open(f'/proc/{pid}/stat') as f:
                pid = int(f.read().split()[3])
        except Exception:
            break
        if pid <= 1:
            break

    found = []
    for entry in os.listdir('/proc'):
        if not entry.isdigit():
            continue
        p = int(entry)
        if p in ancestors:
            continue
        try:
            with open(f'/proc/{p}/cmdline', 'rb') as f:
                cmd = f.read().replace(b'\x00', b' ').decode('utf-8', 'replace')
        except Exception:
            continue
        if cmd.strip() and any(pat in cmd for pat in _NAV2_PATTERNS):
            found.append((p, cmd[:90]))
    return found


def _cleanup(context):
    if context.launch_configurations.get('cleanup', 'true').lower() not in ('true', '1', 'yes'):
        return []
    found = _find_stale()
    if not found:
        print('[cleanup] 导航层没有残留进程')
        return []
    for p, cmd in found:
        print(f'[cleanup] 杀掉 pid={p}  {cmd}')
        try:
            os.kill(p, 9)
        except Exception as e:
            print(f'[cleanup]   失败: {e}')
    time.sleep(4)
    print('[cleanup] 导航层清理完成，共 %d 个' % len(found))
    return []


def generate_launch_description():
    pkg_root = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    pkg_share = get_package_share_directory("my_robot_description")

    params_file = os.path.join(pkg_root, "config", "nav2_params.yaml")
    # 用 pkg_root 而不是 pkg_share：maps 里新增文件时不用重编译，改完立即生效
    default_map = os.path.join(pkg_root, "maps", "7v7map.yaml")
    rviz_config = os.path.join(pkg_root, "rviz", "nav2_demo.rviz")

    map_file = LaunchConfiguration("map")
    rviz = LaunchConfiguration("rviz")
    sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)

    common_params = [params_file, {"use_sim_time": sim_time}]

    # ---------- ① 各个 server ----------
    stage1 = [
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=common_params + [{"yaml_filename": map_file}],
        ),
        Node(
            package="nav2_amcl",
            executable="amcl",
            name="amcl",
            output="screen",
            parameters=common_params,
        ),
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=common_params,
        ),
        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            parameters=common_params,
            remappings=[("cmd_vel", "cmd_vel")],
        ),
        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            parameters=common_params,
        ),
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            parameters=common_params,
        ),
    ]

    # ---------- ② 定位层激活（map_server + amcl 先就位，导航才有 map->odom）----------
    stage2 = [
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_localization",
            output="screen",
            parameters=[{
                "use_sim_time": sim_time,
                "autostart": True,
                "bond_timeout": 0.0,
                "node_names": ["map_server", "amcl"],
            }],
        ),
    ]

    # ---------- ③ 导航层激活 + RViz ----------
    stage3 = [
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[{
                "use_sim_time": sim_time,
                "autostart": True,
                "bond_timeout": 0.0,
                "node_names": [
                    "controller_server",
                    "planner_server",
                    "behavior_server",
                    "bt_navigator",
                ],
            }],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config],
            output="screen",
            condition=IfCondition(rviz),
        ),
    ]

    return LaunchDescription([
        DeclareLaunchArgument("cleanup", default_value="true",
                              description="启动前杀掉上一轮的 Nav2 残留进程"),
        OpaqueFunction(function=_cleanup),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("map", default_value=default_map,
                              description="地图 yaml 的绝对路径"),

        # 三个阶段错开，避免 lifecycle 的 change_state 服务在节点还没就绪时超时
        TimerAction(period=0.0, actions=stage1),
        TimerAction(period=8.0, actions=stage2),
        TimerAction(period=16.0, actions=stage3),
    ])
