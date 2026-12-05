"""Start the wearable model in its own Gazebo partition and ROS domain."""
import os
import subprocess
import sys
from datetime import datetime
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration


def start(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    graphical = arg("gui").lower() == "true"
    start_paused = arg("paused").lower() == "true"
    share = Path(get_package_share_directory("lle_level_walk"))
    plugins = Path(get_package_prefix("lle_level_walk")) / "lib"
    project = Path(arg("source")).expanduser().resolve()
    runs = Path(arg("runs")).expanduser()
    trial = runs / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    trial.mkdir(parents=True)
    world = trial / "level_walk.sdf"
    subprocess.run([sys.executable, str(share / "scripts/build_world.py"),
                    "--source", str(project), "--output", str(world)], check=True)
    env = {
        "ROS_DOMAIN_ID": arg("domain"),
        "IGN_PARTITION": arg("partition"),
        "IGN_GAZEBO_SYSTEM_PLUGIN_PATH": os.pathsep.join(
            [str(plugins), os.environ.get("IGN_GAZEBO_SYSTEM_PLUGIN_PATH", "")]),
        "LLE_WALK_CSV": str(trial / "contact.csv"),
        "LLE_WALK_CONTROL_CSV": str(trial / "control.csv"),
        "LLE_WALK_START_PAUSED": "1" if start_paused else "0",
    }
    command = ["ign", "gazebo", "-v", "2", "-s"]
    if not graphical and not start_paused:
        command.append("-r")
    if int(arg("iterations")) > 0:
        command += ["--iterations", arg("iterations")]
    server = ExecuteProcess(cmd=command + [str(world)], additional_env=env, output="screen")
    bridge_executable = Path(get_package_prefix("ros_gz_bridge")) / "lib/ros_gz_bridge/parameter_bridge"
    bridge = ExecuteProcess(
        cmd=[str(bridge_executable),
             "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"], additional_env=env, output="screen")
    actions = [RegisterEventHandler(OnProcessExit(target_action=server,
        on_exit=[EmitEvent(event=Shutdown(reason="Gazebo simulation finished"))])), server, bridge]
    if graphical:
        client = ExecuteProcess(cmd=[sys.executable, str(share / "launch/view.py"), str(trial)],
                                additional_env=env, output="screen")
        actions.extend([RegisterEventHandler(OnProcessExit(target_action=client,
            on_exit=[EmitEvent(event=Shutdown(reason="Wearer window closed"))])), client])
    print(f"Wearer simulation results: {trial}", flush=True)
    return actions


def generate_launch_description():
    defaults = {"gui": "true", "source": "~/2026lle/lle", "runs": "~/lle-level-walk-runs",
                "partition": "lle_wearer_level_walk", "domain": "43", "iterations": "0", "paused": "false"}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
                             + [OpaqueFunction(function=start)])
