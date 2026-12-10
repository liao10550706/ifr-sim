"""
sim.launch.py —— 只启动仿真：Gazebo + 机器人 + robot_state_publisher

不含 Nav2。适合：
  · 只想看车、手动遥控
  · 自己跑 slam_toolbox 建图
  · 单独调试某一个 Nav2 节点

用法：
  ros2 launch my_robot_description sim.launch.py
  ros2 launch my_robot_description sim.launch.py gui:=false     # 不开 Gazebo 窗口
  ros2 launch my_robot_description sim.launch.py cleanup:=false # 不清理残留

起完仿真后，另开终端再起导航：
  ros2 launch my_robot_description nav2.launch.py
"""

import os
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# 本文件只清理【仿真层】的残留。
# 不要在这里杀 nav2 节点 —— 那归 nav2.launch.py 管。
_SIM_PATTERNS = [
    'gzserver',
    'gzclient',
    '/lib/gazebo_ros/spawn_entity.py',
    '/lib/robot_state_publisher/robot_state_publisher',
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
        if cmd.strip() and any(pat in cmd for pat in _SIM_PATTERNS):
            found.append((p, cmd[:90]))
    return found


def _cleanup(context):
    if context.launch_configurations.get('cleanup', 'true').lower() not in ('true', '1', 'yes'):
        return []
    found = _find_stale()
    if not found:
        print('[cleanup] 仿真层没有残留进程')
        return []
    for p, cmd in found:
        print(f'[cleanup] 杀掉 pid={p}  {cmd}')
        try:
            os.kill(p, 9)
        except Exception as e:
            print(f'[cleanup]   失败: {e}')
    time.sleep(4)
    print('[cleanup] 仿真层清理完成，共 %d 个' % len(found))
    return []


def generate_launch_description():
    pkg_root = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    pkg_share = get_package_share_directory("my_robot_description")

    xacro_file = os.path.join(
        pkg_share, "urdf", "xacro", "gazebo", "my_robot_base_gazebo.xacro"
    )
    urdf_file = os.path.join(
        pkg_root, "urdf", "xacro", "gazebo", "my_robot_base_gazebo.urdf"
    )
    world_file = os.path.join(pkg_share, "world", "2023_v_4_1.world")

    with open(urdf_file, "w") as f:
        subprocess.check_call(["xacro", "--inorder", xacro_file], stdout=f)
    with open(urdf_file) as f:
        robot_description = f.read()

    gui = LaunchConfiguration("gui")

    nodes = [
        Node(
            package="gazebo_ros",
            executable="spawn_entity.py",
            output="screen",
            arguments=[
                "-file", urdf_file,
                "-entity", "my_robot",
                "-x", "7", "-y", "4", "-z", "0.2",
            ],
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description,
                         "use_sim_time": True}],
        ),
    ]

    return LaunchDescription([
        DeclareLaunchArgument("cleanup", default_value="true",
                              description="启动前杀掉上一轮的仿真残留进程"),
        OpaqueFunction(function=_cleanup),
        DeclareLaunchArgument("gui", default_value="true"),

        # 两个插件缺一不可：
        #   libgazebo_ros_init.so     → 发布 /clock。没有它，所有 use_sim_time 节点的
        #                               now() 永远卡在 0，costmap 时间门控永不成立
        #   libgazebo_ros_factory.so  → 提供 /spawn_entity，用来生成机器人
        ExecuteProcess(
            cmd=["gzserver", "--verbose",
                 "-s", "libgazebo_ros_init.so",
                 "-s", "libgazebo_ros_factory.so",
                 world_file],
            output="screen",
        ),
        ExecuteProcess(
            cmd=["gzclient"],
            output="screen",
            condition=IfCondition(gui),
        ),

        # 等 Gazebo 起来再 spawn
        TimerAction(period=5.0, actions=nodes),
    ])
