"""Berlin training launch with the existing simulator and localization."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import EmitEvent, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

MAP = Path(__file__).resolve().parents[1] / "stack_master/maps/berlin"


def generate_launch_description():
    sim = Path(get_package_share_directory("stack_master")) / "config/SIM"
    localization = Path(get_package_share_directory("particle_filter")) / "launch/localize_launch.py"
    bridge = Node(package="f1tenth_gym_ros", executable="gym_bridge", name="bridge",
             parameters=[str(sim / "sim.yaml"), {"map_path": str(MAP / "berlin.yaml"),
                                                  "sim_params": str(sim / "sim_params.yaml")}])
    return LaunchDescription([
        RegisterEventHandler(OnProcessExit(target_action=bridge, on_exit=[EmitEvent(event=Shutdown())])),
        bridge,
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(localization)),
                                 launch_arguments={"map_path": str(MAP), "map_name": "berlin"}.items()),
        Node(package="stack_master", executable="berlin_sensor_odom"),
    ])
