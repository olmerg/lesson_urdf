# Copyright 2026 Olmer Garcia-Bedoya
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_dir = get_package_share_directory('lesson_urdf')
    mujoco_model = LaunchConfiguration('mujoco_model')
    urdf_file = LaunchConfiguration('urdf_file')
    use_rviz = LaunchConfiguration('use_rviz')

    return LaunchDescription([
        DeclareLaunchArgument(
            'mujoco_model',
            default_value=os.path.join(
                package_dir, 'mujoco', 'scenes', 'arm_scene.xml'
            ),
            description='MJCF scene used by MuJoCo.',
        ),
        DeclareLaunchArgument(
            'urdf_file',
            default_value=os.path.join(
                package_dir, 'urdf', 'planar_3dof.urdf'
            ),
            description='URDF used by robot_state_publisher.',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Start RViz for the ROS 2 view.',
        ),
        Node(
            package='lesson_urdf',
            executable='mujoco_ros_bridge',
            name='mujoco_ros_bridge',
            output='screen',
            arguments=[
                '--model', mujoco_model,
            ],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_command_gui',
            output='screen',
            parameters=[{
                'robot_description': ParameterValue(
                    Command(['cat ', urdf_file]),
                    value_type=str,
                ),
            }],
            remappings=[
                ('/joint_states', '/joint_commands'),
            ],
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': ParameterValue(
                    Command(['cat ', urdf_file]),
                    value_type=str,
                ),
            }],
        ),
        Node(
            condition=IfCondition(use_rviz),
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', os.path.join(package_dir, 'rviz', 'view.rviz')],
        ),
    ])
