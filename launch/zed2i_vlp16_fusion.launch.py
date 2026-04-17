from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    workspace_root = Path(__file__).resolve().parents[1]
    zed_launch = workspace_root / 'src' / 'zed-ros2-wrapper' / 'zed_wrapper' / 'launch' / 'zed_camera.launch.py'
    velodyne_launch = Path(get_package_share_directory('velodyne')) / 'launch' / 'velodyne-all-nodes-VLP16-launch.py'
    fusion_params = workspace_root / 'src' / 'vlp16zed2ifusion' / 'config' / 'fusion_overlay_params.yaml'
    fusion_rviz = workspace_root / 'src' / 'vlp16zed2ifusion' / 'rviz' / 'fusion_visualization.rviz'

    zed_serial_number = LaunchConfiguration('zed_serial_number')
    enable_rviz = LaunchConfiguration('enable_rviz')

    return LaunchDescription([
        DeclareLaunchArgument(
            'zed_serial_number',
            default_value='0',
            description='Optional ZED serial number. Use 0 to open the first available camera.',
        ),
        DeclareLaunchArgument(
            'enable_rviz',
            default_value='true',
            description='Launch RViz together with the sensor fusion stack.',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(zed_launch)),
            launch_arguments={
                'camera_model': 'zed2i',
                'camera_name': 'zed',
                'serial_number': zed_serial_number,
                'publish_urdf': 'true',
                'publish_tf': 'false',
                'publish_map_tf': 'false',
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(velodyne_launch)),
        ),
        Node(
            package='vlp16zed2ifusion',
            executable='fusion_overlay_node',
            name='vlp16zed2ifusion',
            output='screen',
            parameters=[str(fusion_params)],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='vlp16zed2ifusion_rviz',
            output='screen',
            arguments=['-d', str(fusion_rviz)],
            condition=IfCondition(enable_rviz),
        ),
    ])
