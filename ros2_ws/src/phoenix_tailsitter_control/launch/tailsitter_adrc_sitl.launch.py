"""Run the Alpha SITL plant with exactly one low-speed ADRC controller."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    alpha_launch = Path(__file__).with_name('tailsitter_alpha_sitl.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('output_enabled', default_value='false'),
        DeclareLaunchArgument('attitude_rate_hz', default_value='400', choices=['200', '400']),
        DeclareLaunchArgument('position_rate_hz', default_value='100.0'),
        DeclareLaunchArgument('setpoint_source', default_value='trajectory',
                              choices=['trajectory', 'takeoff']),
        DeclareLaunchArgument('takeoff_height_m', default_value='1.0'),
        DeclareLaunchArgument('takeoff_duration_s', default_value='5.0'),
        # Reuse PX4, the Gazebo model and the XRCE agent. Do not start INDI
        # or the joint-state bridge used by its incremental feedback loop.
        GroupAction(scoped=True, actions=[
            SetEnvironmentVariable('PX4_SITL_FAST_ATTITUDE', '1'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(alpha_launch)),
                launch_arguments={
                    'headless': LaunchConfiguration('headless'),
                    'controller_enabled': 'false',
                    'feedback_enabled': 'false',
                }.items(),
            ),
        ]),
        Node(
            package='phoenix_tailsitter_control',
            executable='adrc_tailsitter_controller',
            parameters=[{
                'output_enabled': ParameterValue(
                    LaunchConfiguration('output_enabled'), value_type=bool),
                'attitude_rate_hz': ParameterValue(
                    LaunchConfiguration('attitude_rate_hz'), value_type=float),
                'position_rate_hz': ParameterValue(
                    LaunchConfiguration('position_rate_hz'), value_type=float),
                'setpoint_source': LaunchConfiguration('setpoint_source'),
                'takeoff_height_m': ParameterValue(
                    LaunchConfiguration('takeoff_height_m'), value_type=float),
                'takeoff_duration_s': ParameterValue(
                    LaunchConfiguration('takeoff_duration_s'), value_type=float),
            }],
            output='screen',
        ),
    ])
