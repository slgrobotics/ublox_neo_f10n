"""

Created by OpenAI GPT-6 (Codex) on 2026-12-31. This code was generated
by AI and likely has not been reviewed by a human.

Configure dual-band UBX output in receiver RAM and publish navigation topics.
GPS L5 uses L1 health by default. The second command restores native L5 checks.

ros2 launch ublox_f10n_node f10n.launch.py

ros2 launch ublox_f10n_node f10n.launch.py gps_l5_health_override:=false

"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = dict(port='/dev/ttyUSB0', baud='38400', rate_hz='5', frame_id='gps')
    params = {k: ParameterValue(LaunchConfiguration(k),
                                value_type=int if k in ('baud', 'rate_hz') else str)
              for k in defaults}
    covariance = {
        'horizontal_covariance_multiplier': ('1.0', 'Horizontal variance multiplier (>= 1).'),
        'horizontal_covariance_floor': ('0.0', 'Minimum horizontal principal variance in m².'),
    }
    for key in covariance:
        params[key] = ParameterValue(LaunchConfiguration(key), value_type=float)
    params['gps_l5_health_override'] = ParameterValue(
        LaunchConfiguration('gps_l5_health_override'), value_type=bool)
    return LaunchDescription([
        *(DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()),
        *(DeclareLaunchArgument(k, default_value=v, description=description)
          for k, (v, description) in covariance.items()),
        DeclareLaunchArgument(
            'gps_l5_health_override', default_value='true', choices=['true', 'false'],
            description='For evaluation, use GPS L1 health for GPS L5 in receiver RAM.'),
        Node(package='ublox_f10n_node', executable='run_f10n.py', output='screen',
             parameters=[params]),
    ])
