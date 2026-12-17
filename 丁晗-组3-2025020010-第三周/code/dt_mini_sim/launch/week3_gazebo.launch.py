import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg_sim = get_package_share_directory('dt_mini_sim')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    world_file = os.path.join(pkg_sim, 'worlds', 'week3_world.world')
    xacro_file = os.path.join(pkg_sim, 'urdf', 'dt_mini.urdf.xacro')

    # 解析 xacro 生成完整的 URDF 描述
    robot_desc = xacro.process_file(xacro_file).toxml()

    # 1. 启动 Gazebo 并加载自定义障碍物场景
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': world_file}.items(),
    )

    # 2. 发布机器人模型与各关节 TF
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_desc,
            'use_sim_time': True,
        }],
    )

    # 3. 在仿真场地原点上方 0.15m 处生成四轮小车实体
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'dt_mini',
            '-x', '0.0', '-y', '0.0', '-z', '0.15',
        ],
    )

    return LaunchDescription([
        gazebo,
        robot_state_publisher,
        spawn_entity,
    ])