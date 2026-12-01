"""RGB-D recording: ZED Mini head and USB-port-assigned wrist cameras."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    root = Path(get_package_share_directory('ffw_bringup'))/'launch'
    depth = Path(get_package_share_directory('ffw_teleop'))/'config/recording_head_depth.yaml'
    head = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(root/'camera_zed.launch.py')),
        launch_arguments={'camera_model':'zedm', 'ros_params_override_path':str(depth)}.items())
    wrists = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(root/'camera_realsense.launch.py')),
        launch_arguments={'enable_head_camera':'false', 'auto_assign_cameras':'true',
                          'colorizer.enable1':'false', 'colorizer.enable2':'false'}.items())
    return LaunchDescription([head, TimerAction(period=5.,actions=[wrists])])
