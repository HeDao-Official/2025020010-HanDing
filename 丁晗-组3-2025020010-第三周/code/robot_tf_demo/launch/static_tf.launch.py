from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # 1. base_link -> camera_link (x=0.20, y=0, z=0.30)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_camera',
            arguments=[
                '--x', '0.20', '--y', '0', '--z', '0.30',
                '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                '--frame-id', 'base_link',
                '--child-frame-id', 'camera_link',
            ],
        ),
        # 2. base_link -> laser (x=0.15, y=0, z=0.20)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_laser',
            arguments=[
                '--x', '0.15', '--y', '0', '--z', '0.20',
                '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                '--frame-id', 'base_link',
                '--child-frame-id', 'laser',
            ],
        ),
        # 3. base_link -> imu_link (x=0, y=0, z=0.10)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_imu',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0.10',
                '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                '--frame-id', 'base_link',
                '--child-frame-id', 'imu_link',
            ],
        ),
        # 4. camera_link -> camera_optical_frame (REP 103 光学坐标系四元数)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_to_optical',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--qx', '-0.5', '--qy', '0.5', '--qz', '-0.5', '--qw', '0.5',
                '--frame-id', 'camera_link',
                '--child-frame-id', 'camera_optical_frame',
            ],
        ),
    ])