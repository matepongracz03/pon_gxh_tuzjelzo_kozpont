from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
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
    ])

