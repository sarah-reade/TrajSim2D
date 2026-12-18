from math import pi

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_moveit_node(context):
    planner_config_file = LaunchConfiguration("planner_config_file").perform(context)
    parameters = {
        "display_trajectory": True,
        "save_planner_diagnostics": ParameterValue(
            LaunchConfiguration("save_planner_diagnostics"), value_type=bool
        ),
        "planner_config_file": ParameterValue(planner_config_file, value_type=str),
    }
    if not planner_config_file:
        # An empty gene file argument uses the bounds that ship with the YAML.
        parameters["mempbga_gene_bounds_file"] = ParameterValue(
            LaunchConfiguration("mempbga_gene_bounds_file"), value_type=str
        )
        for name, value_type in (
            ("rrt_seed", int),
            ("retime_validated_apf_path", bool),
            ("apf_retiming_budget_s", float),
        ):
            argument = LaunchConfiguration(name)
            if argument.perform(context):
                parameters[name] = ParameterValue(argument, value_type=value_type)
    return [Node(package="trajsim2d_ros", executable="trajsim2d_moveit_node", output="screen",
                 parameters=[parameters], respawn=True)]


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument("save_planner_diagnostics", default_value="true",
                               description="Save adhesion-safe planner diagnostics in each result folder"),
         DeclareLaunchArgument("planner_config_file", default_value="",
                               description="Complete MoveIt planner YAML for this domain"),
         DeclareLaunchArgument("mempbga_gene_bounds_file", default_value="",
                               description="YAML file mapping MemPBGA planner IDs to gene bounds, or none"),
         DeclareLaunchArgument("rrt_seed", default_value="", description="RRT seed, or -1 for wall-clock seeding"),
         DeclareLaunchArgument("retime_validated_apf_path", default_value=""),
         DeclareLaunchArgument("apf_retiming_budget_s", default_value=""),
         OpaqueFunction(function=_launch_moveit_node),
         Node(package="trajsim2d_ros", executable="moveit_launch_node", output="screen"),
         
         Node(package="tf2_ros",executable="static_transform_publisher",
            name="world_to_map_broadcaster",
            arguments=[
                "--x", "0",
                "--y", "0",
                "--z", "0",
                "--roll", str(pi / 2),
                "--pitch", "0",
                "--yaw", "0",
                "--frame-id", "world",
                "--child-frame-id", "map",
            ],output="screen")]
    )
