"""
stm32_bridge'i robot(lar) için başlatır; donanımda isteğe bağlı micro-ROS agent.

Simülasyonda köprüyü rob_one/launch_sim.launch.py zaten başlatır. Bu dosya donanım
(veya tek başına deneme) içindir:

  ros2 launch stm32_bridge bridge.launch.py robots:=amr_1 hardware_mode:=true
      start_agent:=true serial_device:=/dev/ttyACM0
"""

import os

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context, *args, **kwargs):
    pkg = get_package_share_directory('stm32_bridge')
    params = os.path.join(pkg, 'config', 'stm32_bridge_params.yaml')
    hw = LaunchConfiguration('hardware_mode').perform(context).lower() in ('true', '1')
    robots = [r.strip() for r in
              LaunchConfiguration('robots').perform(context).split(',') if r.strip()]
    actions = []
    for ns in robots:
        actions.append(Node(
            package='stm32_bridge', executable='stm32_bridge', name='stm32_bridge',
            namespace=ns, output='screen',
            parameters=[params, {'hardware_mode': hw, 'use_sim_time': not hw,
                                 'agent_id': ns}]))
    if hw and LaunchConfiguration('start_agent').perform(context).lower() in ('true', '1'):
        dev = LaunchConfiguration('serial_device').perform(context)
        baud = LaunchConfiguration('baudrate').perform(context)
        try:
            get_package_share_directory('micro_ros_agent')
            agent_found = True
        except PackageNotFoundError:
            agent_found = False
        if agent_found:
            actions.append(ExecuteProcess(
                cmd=['ros2', 'run', 'micro_ros_agent', 'micro_ros_agent', 'serial',
                     '--dev', dev, '-b', baud], output='screen'))
        else:
            actions.append(LogInfo(msg=(
                'micro_ros_agent bulunamadı: README.md "micro-ROS agent kurulumu" '
                'bölümüne bakın. Köprü yine de başlatıldı; kalp atışı gelmediği için '
                'kilitli E-Stop durumunda kalacaktır.')))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='amr_1'),
        DeclareLaunchArgument('hardware_mode', default_value='false'),
        DeclareLaunchArgument('start_agent', default_value='false'),
        DeclareLaunchArgument('serial_device', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('baudrate', default_value='921600'),
        OpaqueFunction(function=_nodes),
    ])
