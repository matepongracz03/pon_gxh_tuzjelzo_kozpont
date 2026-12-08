import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('pon_gxh_tuzjelzo_kozpont')
    rviz_config = os.path.join(pkg_dir, 'config', 'hoterkep.rviz')

    return LaunchDescription([
        Node(
            package='pon_gxh_tuzjelzo_kozpont',
            executable='szimulacio_node',
            name='szimulacio_node',
            output='screen'
        ),
        Node(
            package='pon_gxh_tuzjelzo_kozpont',
            executable='hoterkep_epito_node',
            name='hoterkep_epito_node',
            output='screen'
        ),
        Node(
            package='pon_gxh_tuzjelzo_kozpont',
            executable='riaszto_node',
            name='riaszto_node',
            output='screen'
        ),
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node'
        ),
        Node(
            package='teleop_twist_joy',
            executable='teleop_node',
            name='teleop_twist_joy_node',
            parameters=[{
                'require_enable_button': False,
                'axis_linear.x': 1,
                'scale_linear.x': 1.5,
                'axis_angular.yaw': 0,
                'scale_angular.yaw': 2.2,
            }]
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            output='screen'
        ),
    ])
