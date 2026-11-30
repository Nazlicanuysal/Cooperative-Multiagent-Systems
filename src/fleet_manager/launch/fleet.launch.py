"""
Filo katmanı: merkezi Dispatcher + robot başına Agent Card yayıncısı, CBAA ajanı ve DRPA.

Önce simülasyon:   ros2 launch rob_one launch_sim.launch.py
Sonra filo:        ros2 launch fleet_manager fleet.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _robot_nodes(context, *args, **kwargs):
    params = LaunchConfiguration('params_file').perform(context)
    robots = [r.strip().strip('/') for r in
              LaunchConfiguration('robots').perform(context).split(',') if r.strip()]
    nodes = []
    for ns in robots:
        # use_sim_time hem YAML'da hem burada: YAML değiştirilse bile sim saati korunur
        common = dict(namespace=ns, output='screen',
                      parameters=[params, {'use_sim_time': True, 'agent_id': ns}])
        nodes.append(Node(package='fleet_manager', executable='agent_card_publisher',
                          name='agent_card_publisher', **common))
        nodes.append(Node(package='fleet_manager', executable='cbaa_agent',
                          name='cbaa_agent', **common))
        if LaunchConfiguration('drpa').perform(context).lower() in ('true', '1'):
            nodes.append(Node(package='fleet_manager', executable='drpa', name='drpa',
                              **common))
    return nodes


def generate_launch_description():
    pkg = get_package_share_directory('fleet_manager')
    params_file = LaunchConfiguration('params_file')
    dispatcher = Node(
        package='fleet_manager', executable='dispatcher', name='dispatcher',
        output='screen',
        parameters=[params_file, {'use_sim_time': True,
                                  'db_path': LaunchConfiguration('db_path')}])
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='amr_1,amr_2'),
        DeclareLaunchArgument('drpa', default_value='true',
                              description='DRPA kilitlenme dedektörü + sanal engeller'),
        DeclareLaunchArgument(
            'params_file', default_value=os.path.join(pkg, 'config', 'fleet_params.yaml')),
        DeclareLaunchArgument('db_path', default_value='~/.ros/amr_fleet.db',
                              description='SQLite dosyası (repo dışında tutun)'),
        DeclareLaunchArgument('enable_web_ui', default_value='true',
                              description='ISA-101 web paneli (fleet_web_ui)'),
        DeclareLaunchArgument('web_ui_port', default_value='8080'),
        dispatcher,
        OpaqueFunction(function=_robot_nodes),
        Node(package='fleet_manager', executable='fleet_web_ui', name='fleet_web_ui',
             output='screen', condition=IfCondition(LaunchConfiguration('enable_web_ui')),
             parameters=[params_file, {'use_sim_time': True,
                                       'port': LaunchConfiguration('web_ui_port'),
                                       'robots': LaunchConfiguration('robots')}]),
    ])
