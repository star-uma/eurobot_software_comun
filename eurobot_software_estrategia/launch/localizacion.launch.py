import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_estrategia = get_package_share_directory('eurobot_software_estrategia')
    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Usar /clock en simulación o reloj real en el robot físico',
    )

    detector_balizas = Node(
     package='eurobot_software_estrategia',
     executable='localizacion_balizas',
     name='localizacion_balizas_node',
     output='screen',
     parameters=[
         os.path.join(pkg_estrategia, 'config', 'localizacion.yaml'),
         {'use_sim_time': use_sim_time},
     ],
 )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            os.path.join(pkg_estrategia, 'config', 'ekf.yaml'),
            {'use_sim_time': use_sim_time},
        ],
    )

    return LaunchDescription([
        declare_use_sim_time,
        detector_balizas,
        ekf_node,
    ])