from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument("save_planner_diagnostics", default_value="false",
                               description="Save adhesion-safe planner diagnostics in each result folder"),
         DeclareLaunchArgument("retime_validated_apf_path", default_value="true"),
         DeclareLaunchArgument("apf_retiming_budget_s", default_value="2.5"),
         Node(package="trajsim2d_ros", executable="trajsim2d_moveit_node", output="screen",
              parameters=[{
                  "display_trajectory": True,
                  "save_planner_diagnostics": ParameterValue(
                      LaunchConfiguration("save_planner_diagnostics"), value_type=bool
                  ),
                  "retime_validated_apf_path": ParameterValue(
                      LaunchConfiguration("retime_validated_apf_path"), value_type=bool
                  ),
                  "apf_retiming_budget_s": ParameterValue(
                      LaunchConfiguration("apf_retiming_budget_s"), value_type=float
                  ),
              }], respawn=True),
         Node(package="trajsim2d_ros", executable="moveit_launch_node", output="screen"),
         
         Node(package="tf2_ros",executable="static_transform_publisher",
            name="world_to_map_broadcaster",
            arguments=[
                "--x", "0",
                "--y", "0",
                "--z", "0",
                "--roll", "0",
                "--pitch", "0",
                "--yaw", "0",
                "--frame-id", "world",
                "--child-frame-id", "map",
            ],output="screen")]
    )
