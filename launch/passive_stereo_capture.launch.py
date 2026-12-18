"""Capture pipeline, optional visualization, and explicit parameter overrides."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def package_file(*parts):
    return PathJoinSubstitution([FindPackageShare("passive_stereo_capture"), *parts])


IMAGE_ARGUMENTS = {"color_conversion_backend", "raw_pixel_format", "acquisition_mode"}


def capture_node(context, include_image_arguments=True):
    parameter_arguments = {
        "color_conversion_backend": "color_conversion_backend",
        "raw_pixel_format": "raw_pixel_format",
        "acquisition_mode": "acquisition_mode",
        "slam_enabled": "slam",
        "disparity_enabled": "disparity",
        "mavlink_enabled": "mavlink_enabled",
        "mavlink_bridge_url": "mavlink_bridge_url",
        "mavlink_message": "mavlink_message",
        "slam_ekf_alignment": "slam_ekf_alignment",
    }
    overrides = {
        parameter: LaunchConfiguration(argument)
        for parameter, argument in parameter_arguments.items()
        if include_image_arguments or parameter not in IMAGE_ARGUMENTS
    }
    # Empty preserves the calibration from params_file; an explicit path overrides it.
    calibration = LaunchConfiguration("calibration_file").perform(context)
    if calibration:
        overrides["calibration_file"] = calibration
    return [Node(
        package="passive_stereo_capture", executable="passive_stereo_node",
        name="passive_stereo_node", output="screen",
        parameters=[LaunchConfiguration("params_file"), overrides],
    )]


def pipeline_launch(include_image_arguments=True):
    # name, default, constraints/help; both launch entry points share this table.
    arguments = [
        ("params_file", package_file("config", "passive_stereo_lab.yaml"),
         {"description": "Path to the passive_stereo YAML parameter file"}),
        ("calibration_file", "", {"description": "Override calibration YAML; empty keeps params_file calibration"}),
        ("description", "false", {"description": "Enable robot description"}),
        ("color_conversion_backend", "cuda", {"choices": ["cuda", "cpu"]}),
        ("raw_pixel_format", "BayerRG12p", {"choices": [
            "BayerRG8", "BayerRG10p", "BayerRG12p", "BayerRG10Packed", "BayerRG12Packed"]}),
        ("acquisition_mode", "legacy", {"choices": ["legacy", "raw_bayer"]}),
        ("slam", "false", {"description": "Enable SLAM"}),
        ("disparity", "false", {"description": "Enable Disparity"}),
        ("mavlink_enabled", "false", {"description": "Open the MAVLink bridge inside the capture process"}),
        ("mavlink_bridge_url", "udp://0.0.0.0:0@192.168.2.2:14771",
         {"description": "Direct UDP, TCP or serial connection URL"}),
        ("mavlink_message", "estimate", {"choices": ["estimate", "delta"],
         "description": "Vision MAVLink message type"}),
        ("slam_ekf_alignment", "false",
         {"description": "Align ROS SLAM maps to EKF telemetry from the MAVLink endpoint"}),
    ]
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=default, **options)
          for name, default, options in arguments
          if include_image_arguments or name not in IMAGE_ARGUMENTS],
        OpaqueFunction(function=capture_node, kwargs={"include_image_arguments": include_image_arguments}),
        Node(package="foxglove_bridge", executable="foxglove_bridge", name="foxglove_bridge",
             output="screen", ros_arguments=["--log-level", "ERROR"]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare("voris_description"), "launch", "voris_visualize.launch.py"])),
            condition=IfCondition(LaunchConfiguration("description")),
        ),
    ])


def generate_launch_description():
    return pipeline_launch()
