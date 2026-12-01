"""Launch the supplied Berlin localization nodes in an isolated replay domain."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    state = Path(get_package_share_directory("state_estimation"))
    pf = Path(get_package_share_directory("particle_filter"))
    maps = Path(get_package_share_directory("stack_master")).parents[3] / "stack_master/maps/berlin"
    berlin = maps / "berlin_orig.yaml"
    if not berlin.is_file():
        berlin = maps / "berlin.yaml"

    clock = {"use_sim_time": True}
    return LaunchDescription([
        DeclareLaunchArgument("map_yaml", default_value=str(berlin)),
        Node(package="nav2_map_server", executable="map_server", name="map_server",
             parameters=[{"yaml_filename": LaunchConfiguration("map_yaml"), "frame_id": "map"}],
             output="screen"),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_localization",
             parameters=[{"autostart": True, "node_names": ["map_server"], "bond_timeout": 0.0}],
             output="screen"),
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node",
             parameters=[str(state / "config/ekf_sim.yaml"), clock],
             remappings=[("/odometry/filtered", "/early_fusion/odom")], output="screen"),
        Node(package="particle_filter", executable="particle_filter", name="particle_filter",
             parameters=[str(pf / "config/localize.yaml"), clock], output="screen"),
    ])
