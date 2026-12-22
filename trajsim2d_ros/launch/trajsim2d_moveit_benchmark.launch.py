from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    EmitEvent
)
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _on_auto_exit(event, context):
    if context.is_shutdown:
        return []
    if event.returncode != 0:
        raise RuntimeError(f"auto_node exited with code {event.returncode}")
    return [EmitEvent(event=Shutdown(reason="auto_node finished"))]

def generate_launch_description():
    package_dir = Path(get_package_share_directory("trajsim2d_ros"))
    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(package_dir / "launch" / "trajsim2d_moveit.launch.py")
        ),
        launch_arguments={
            "planner_config_file": LaunchConfiguration("planner_config_file"),
            "rrt_seed": LaunchConfiguration("rrt_seed"),
            "save_planner_diagnostics": LaunchConfiguration("save_planner_diagnostics"),
            "mempbga_gene_bounds_file": LaunchConfiguration("mempbga_gene_bounds_file"),
            "retime_validated_apf_path": LaunchConfiguration("retime_validated_apf_path"),
            "apf_retiming_budget_s": LaunchConfiguration("apf_retiming_budget_s"),
        }.items(),
    )

    auto_node = Node(
        package="trajsim2d_ros",
        executable="auto_node",
        output="screen",
        parameters=[{
            "benchmark_job": ParameterValue(LaunchConfiguration("benchmark_job"), value_type=str),
            "planning_time": ParameterValue(LaunchConfiguration("planning_time"), value_type=float),
            "repeats": ParameterValue(LaunchConfiguration("repeats"), value_type=int),
            "run_until_success": ParameterValue(LaunchConfiguration("run_until_success"), value_type=bool),
            "results_folder": ParameterValue(LaunchConfiguration("results_folder"), value_type=str),
        }],
    )

    shutdown_on_auto_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=auto_node,
            on_exit=_on_auto_exit,
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument("benchmark_job", default_value="", description="Benchmark job as JSON"),
        DeclareLaunchArgument("planning_time", default_value="1200.0"),
        DeclareLaunchArgument("repeats", default_value="10"),
        DeclareLaunchArgument("run_until_success", default_value="false",
                              description="Stop repeating each environment and planner pair after its first success"),
        DeclareLaunchArgument("results_folder", default_value="/home/ewalker/Downloads/moveit/results/"),
        DeclareLaunchArgument("save_planner_diagnostics", default_value="true"),
        DeclareLaunchArgument("planner_config_file", default_value="",
                              description="Complete MoveIt planner YAML for this domain"),
        DeclareLaunchArgument("mempbga_gene_bounds_file", default_value=""),
        DeclareLaunchArgument("rrt_seed", default_value="", description="RRT seed, or -1 for wall-clock seeding"),
        DeclareLaunchArgument("retime_validated_apf_path", default_value=""),
        DeclareLaunchArgument("apf_retiming_budget_s", default_value=""),
        shutdown_on_auto_exit,
        moveit_launch,
        auto_node,
    ])
