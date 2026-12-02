import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration, Command
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    # Değişken tanımları
    use_sim_time = LaunchConfiguration('use_sim_time')
    prefix = LaunchConfiguration('prefix')
    chassis_mass = LaunchConfiguration('chassis_mass')
    wheel_offset_y = LaunchConfiguration('wheel_offset_y')

    pkg_path = os.path.join(get_package_share_directory('rob_one'))
    xacro_file = os.path.join(pkg_path, 'description', 'robot.urdf.xacro')

    # Xacro komutuna 'prefix' argümanını ekliyoruz
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' prefix:=', prefix,
                 ' chassis_mass:=', chassis_mass, ' wheel_offset_y:=', wheel_offset_y]),
        value_type=str
    )
    
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time
        }]
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use sim time if true'),
        DeclareLaunchArgument(
            'prefix',
            default_value='',
            description='TF prefix for multi-agent (e.g. amr_1/)'),
        DeclareLaunchArgument(
            'chassis_mass',
            default_value='3.80',
            description='Şasi kütlesi [kg] (prototipler arası fark)'),
        DeclareLaunchArgument(
            'wheel_offset_y',
            default_value='0.125',
            description='Tekerlek y ofseti [m]; iz genişliği = 2 x wheel_offset_y'),
        node_robot_state_publisher
    ])