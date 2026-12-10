"""
slam.launch.py —— 只启动 slam_toolbox 建图（配合 sim.launch.py 使用）

它顶替 nav2.launch.py 里的 map_server + amcl：
  · 发布 /map（边走边长）
  · 发布 map→odom 变换

注意：同一个时刻，slam.launch.py 和 nav2.launch.py 只能开一个 —— 两者都发
map→odom，同时开会互相打架。

完整建图流程：
  终端 1:  ros2 launch my_robot_description sim.launch.py
  终端 2:  ros2 launch my_robot_description slam.launch.py
  终端 3:  ros2 run teleop_twist_keyboard teleop_twist_keyboard   # 开着车走一圈
  终端 4:  ros2 run nav2_map_server map_saver_cli -f my_map \
             --ros-args -p use_sim_time:=true

存好图之后：关掉 slam.launch.py 和仿真，重新起仿真，再用这张图导航：
  ros2 launch my_robot_description nav2.launch.py \
    map:=/home/teresa/ifr_sim_ws/2025RMU_IFR_SIMULATION/src/my_robot_description/maps/my_map.yaml

参数：
  rviz:=false        不起 RViz
  cleanup:=false     不清理上一轮的建图残留
"""

import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# 只清理建图层的残留，不碰 gzserver，也不碰 nav2 的节点
_SLAM_PATTERNS = [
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
        if cmd.strip() and any(pat in cmd for pat in _SLAM_PATTERNS):
            found.append((p, cmd[:90]))
    return found


def _cleanup(context):
    if context.launch_configurations.get('cleanup', 'true').lower() not in ('true', '1', 'yes'):
        return []
    found = _find_stale()
    if not found:
        print('[cleanup] 建图层没有残留进程')
        return []
    for p, cmd in found:
        print(f'[cleanup] 杀掉 pid={p}  {cmd}')
        try:
            os.kill(p, 9)
        except Exception as e:
            print(f'[cleanup]   失败: {e}')
    time.sleep(3)
    print('[cleanup] 建图层清理完成，共 %d 个' % len(found))
    return []


def generate_launch_description():
    pkg_root = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))

    slam_params = os.path.join(pkg_root, "config", "slam_params.yaml")
    rviz_config = os.path.join(pkg_root, "rviz", "nav2_demo.rviz")

    rviz = LaunchConfiguration("rviz")
    sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)

    nodes = [
        # slam_toolbox 默认 use_lifecycle_manager=false，会自己 configure+activate，
        # 所以不需要 lifecycle_manager 去管它。
        Node(
            package="slam_toolbox",
            executable="async_slam_toolbox_node",
            name="slam_toolbox",
            output="screen",
            parameters=[slam_params, {"use_sim_time": sim_time}],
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
                              description="启动前杀掉上一轮的建图残留进程"),
        OpaqueFunction(function=_cleanup),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
    ] + nodes)
