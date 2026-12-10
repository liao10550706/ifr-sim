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



# 启动前清理上一轮残留
_STALE_PATTERNS = [
    '/lib/gazebo_ros/spawn_entity.py',
    'gzserver',
    'gzclient',
    '/lib/nav2_amcl/amcl',
    '/lib/nav2_map_server/map_server',
    '/lib/nav2_controller/controller_server',
    '/lib/nav2_planner/planner_server',
    '/lib/nav2_bt_navigator/bt_navigator',
    '/lib/nav2_behaviors/behavior_server',
    '/lib/nav2_lifecycle_manager/lifecycle_manager',
    '/lib/rviz2/rviz2',
]


_PROTECT = {'bash', 'sh', 'python3', 'python', 'ros2', 'launch'}


def _find_stale():
    mypid = os.getpid()
    ancestors = set()
    pid = mypid
    for _ in range(10):
        ancestors.add(pid)
        try:
            with open(f'/proc/{pid}/stat') as f:
                fields = f.read().split()
            pid = int(fields[3])
        except Exception:
            break
        if pid <= 1:
            break

    found = []
    for entry in os.listdir('/proc'):
        if not entry.isdigit():
            continue
        pid = int(entry)
        if pid in ancestors:
            continue
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                cmd = f.read().replace(b'\x00', b' ').decode('utf-8', 'replace')
        except Exception:
            continue
        if not cmd.strip():
            continue
        if any(pat in cmd for pat in _STALE_PATTERNS):
            found.append((pid, cmd[:90]))
    return found


def _cleanup_stale():
    found = _find_stale()
    if not found:
        print('[cleanup] 没有残留进程')
        return
    for pid, cmd in found:
        print(f'[cleanup] 杀掉 pid={pid}  {cmd}')
        try:
            os.kill(pid, 9)
        except Exception as e:
            print(f'[cleanup]   失败: {e}')
    time.sleep(4)
    left = _find_stale()
    if left:
        print(f'[cleanup] 仍有 {len(left)} 个残留')
    else:
        print(f'[cleanup] 清理完成，共 {len(found)} 个')


def _cleanup(context):
    flag = context.launch_configurations.get('cleanup', 'true').lower()
    if flag in ('true', '1', 'yes'):
        _cleanup_stale()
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

    params_file = os.path.join(pkg_root, "config", "nav2_params.yaml")
    default_map = os.path.join(pkg_root, "maps", "7v7map.yaml")
    map_file = LaunchConfiguration("map")
    rviz_config = os.path.join(pkg_root, "rviz", "nav2_demo.rviz")

    with open(urdf_file, "w") as f:
        subprocess.check_call(["xacro", "--inorder", xacro_file], stdout=f)

    with open(urdf_file) as f:
        robot_description = f.read()

    gui = LaunchConfiguration("gui")
    rviz = LaunchConfiguration("rviz")

    common_params = [params_file, {"use_sim_time": True}]

    # ---------- 仿真 + 各个 server ----------
    stage1 = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description, "use_sim_time": True}],
        ),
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

    # ---------- 激活 + 可视化 ----------
    stage2 = [
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_localization",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "autostart": True,
                "bond_timeout": 0.0,
                "node_names": ["map_server", "amcl"],
            }],
        ),
    ]
    stage3 = [
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[{
                "use_sim_time": True,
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
                              description="启动前杀掉上一轮残留进程"),
        OpaqueFunction(function=_cleanup),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument(
            "map",
            default_value=default_map,
            description="地图 yaml 的绝对路径"
        ),

        # 两个插件缺一不可，别删：
        #   libgazebo_ros_init.so     → 发布 /clock。没有它，所有 use_sim_time 节点
        #                               的 now() 永远卡在 0，costmap 的时间门控永不成立，
        #                               /costmap 一条消息都不会发（导航还会"看起来正常"）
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

        TimerAction(period=6.0, actions=stage1),
        TimerAction(period=14.0, actions=stage2),
        TimerAction(period=24.0, actions=stage3),
    ])
