from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch.conditions import IfCondition
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition

def generate_launch_description():

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value='/home/jetson/ros2_ws/src/stereo_passive_process/config/passive_stereo_lab_gig.yaml',

            description='Path to the passive_stereo YAML parameter file'),

        DeclareLaunchArgument(
            'calibration_file',
            default_value= PathJoinSubstitution([FindPackageShare('passive_stereo_capture'),
                                                  'config', 'stereo_calibration_bfs.yaml']),
            description='Path to the OpenCV stereo calibration YAML'),

        DeclareLaunchArgument('description', default_value='false', description='Enable robot description'),
        DeclareLaunchArgument('color_conversion_backend', default_value='cuda', choices=['cuda', 'cpu']),
        DeclareLaunchArgument('raw_pixel_format', default_value='BayerRG12p', choices=['BayerRG8', 'BayerRG10p', 'BayerRG12p', 'BayerRG10Packed', 'BayerRG12Packed']),
        DeclareLaunchArgument('acquisition_mode', default_value='legacy', choices=['legacy', 'raw_bayer']),
        DeclareLaunchArgument('slam', default_value='false', description='Enable SLAM'),
        DeclareLaunchArgument('disparity', default_value='false', description='Enable Disparity'),
        DeclareLaunchArgument('mavlink_enabled', default_value='false',  description='Open the MAVLink bridge inside the capture process'),
        DeclareLaunchArgument('mavlink_bridge_url', default_value="udp://0.0.0.0:0@192.168.2.2:14771", description='Direct UDP, TCP or serial connection URL'),
        DeclareLaunchArgument('mavlink_message', default_value='estimate', choices=['estimate', 'delta'], description='Vision MAVLink message type'),
        DeclareLaunchArgument('slam_ekf_alignment', default_value='false', description='Align ROS SLAM maps to EKF telemetry from the MAVLink endpoint'),

        Node(
            package='passive_stereo_capture',
            executable='passive_stereo_node',
            name='passive_stereo_node',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    # 'calibration_file': LaunchConfiguration('calibration_file'),
                    'color_conversion_backend': LaunchConfiguration('color_conversion_backend'),
                    'raw_pixel_format': LaunchConfiguration('raw_pixel_format'),
                    'acquisition_mode': LaunchConfiguration('acquisition_mode'),
                    'slam_enabled': LaunchConfiguration('slam'),
                    'disparity_enabled': LaunchConfiguration('disparity'),
                    'mavlink_enabled': LaunchConfiguration('mavlink_enabled'),
                    'mavlink_bridge_url': LaunchConfiguration('mavlink_bridge_url'),
                    'mavlink_message': LaunchConfiguration('mavlink_message'),
                    'slam_ekf_alignment': LaunchConfiguration('slam_ekf_alignment'),
                }
            ],
        ),
        Node(
                package='foxglove_bridge',
                executable='foxglove_bridge',
                name='foxglove_bridge',
                output='screen',
                ros_arguments=['--log-level', 'ERROR'],
            ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([PathJoinSubstitution([FindPackageShare('voris_description'), 'launch', 'voris_visualize.launch.py'])]),
            condition=IfCondition(LaunchConfiguration('description')),
        ),
    ])
