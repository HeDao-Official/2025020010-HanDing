import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'robot_tf_demo'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hedao',
    maintainer_email='hedao@todo.todo',
    description='Dynamic and static TF tree demo for ROS 2',
    license='Apache-2.0',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'pose_to_tf = robot_tf_demo.pose_to_tf:main',
        ],
    },
)