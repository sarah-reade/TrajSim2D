# TrajSim2D ROS 2 wrapper

This package exposes the core simulator as the `trajsim2d` node.

## Interfaces

- Subscribes to `trajectory_msgs/msg/JointTrajectory` on
  `/motion_planner/trajectory`. Each point must contain positions for all
  joints, optional velocities for all joints, and strictly increasing
  `time_from_start` values. Joint names must be `joint_1`, `joint_2`, etc.
- Publishes `sensor_msgs/msg/JointState` on `/robot_state`.
- Publishes `sensor_msgs/msg/JointState` on `/goal_pose`. The message contains
  the goal joint configuration.
- Publishes `geometry_msgs/msg/PoseStamped` on `/goal_ee_pose`. The message
  contains the goal end-effector pose in the configured `frame_id`.
- Publishes `nav_msgs/msg/OccupancyGrid` on `/cost_map`.
- Publishes the current manipulator URDF as `std_msgs/msg/String` on
  `/robot_description` whenever an environment is loaded or generated. This
  topic uses transient-local QoS so late subscribers receive the latest
  description. It is not published while the node is `VACANT`.
- Publishes `tf2_msgs/msg/TFMessage` on `/tf`, containing `map` to
  `base_link` and each `link_N` transform.
- Provides the `trajsim2d_ros/action/Simulation` action on `/simulation`.
- The `headless` parameter defaults to `false`. Set it to `true` to disable
  the Matplotlib visualisation.

The action goal values are `0` (get current state), `1` (generate random
environment), `2` (load environment from file), `3` (set the trajectory
processing save location), and `4` (save environment). The action feedback
reports `VACANT`, `STARTUP`, `IDLE`, or `SIMULATING`.

## Running

Build this package in a ROS 2 workspace after installing the Python core
package:

```bash
colcon build --packages-select trajsim2d_ros --symlink-install
ros2 launch trajsim2d_ros trajsim2d.launch.py
```

Set RViz's **Fixed Frame** to `world` for a Z-up view. The standalone and
MoveIt launches publish a static transform that maps a point `(x, y, 0)` in
the simulator's `map` frame to `(x, 0, y)` in `world`. The costmap and goal
end-effector pose are still published in the planar `map` frame.

The MoveIt node waits up to 10 seconds for `/apply_planning_scene` to become
available. After sending the scene, it waits for the separate
`planning_scene_response_timeout` node parameter (default 10 seconds). If
either wait expires, the node logs which wait timed out, fails the current
planning action, and returns to `IDLE`.

### Parallel MoveIt benchmark

Save a config such as `benchmarks.yaml` alongside the numbered environment
directories in `example_environments`, or use absolute paths to the canvases.

```yaml
planning_time: 30.0
repeats: 3
run_until_success: false
jobs:
  - environments: [1/world.canvas, 2/world.canvas]
    planner_config_file: planner_configs/rrt-connect.yaml
    planners:
      ompl: [RRTConnectkConfigDefault]
  - environments: [1/world.canvas, 2/world.canvas, 3/world.canvas, 4/world.canvas]
    planner_config_file: planner_configs/apf.yaml
    planners:
      adhesion_safe: [AS_APF]
```

```bash
ros2 launch trajsim2d_ros trajsim2d_moveit_benchmark_parallel.launch.py \
  config:=/path/to/example_environments/benchmarks.yaml \
  base_domain_id:=20 results_folder:=/path/to/results
```

All jobs start together. In this example they use ROS domains 20 and 21.
Choose a consecutive range of unused domains within 0–101. The default
starting domain is 1. Relative environment paths are resolved from the config
file's directory. Each environment and planner pair gets up to three requests,
each with a 30-second planning time limit. Each attempt has its own directory
under the existing environment and planner results folders.

Set `run_until_success: true` to stop repeating each environment and planner
pair after its first successful request and continue with the next pair.
If every attempt fails, the pair uses all `repeats`. The default is `false`,
which runs all repeats. The single benchmark launch also accepts
`run_until_success:=true`.

Set `max_velocity_scaling_factor` and `max_acceleration_scaling_factor` on a
job to scale each robot's configured joint limits for that job's MoveIt
requests. Each field accepts a number in `(0, 1]` and defaults to `1.0`.
Use a separate job when an environment or planner needs different factors.
The request factors are recorded in `moveit_performance.yaml`.

Copy the complete [motion_planners.yaml](config/motion_planners.yaml) for each
set of parameters you want to run. Set `planner_config_file` on each job to an
absolute path or a path relative to the benchmark YAML. Omit the field to use
the packaged file. The launcher validates every selected file before starting
the jobs. The single-benchmark and interactive MoveIt launches also accept
`planner_config_file:=/absolute/path/to/motion_planners.yaml`.

Each custom file must include every packaged pipeline, planner ID, and required
setting. Edit `ompl.planner_configs.RRTConnectkConfigDefault` for OMPL RRT
Connect, or the exact ID under `adhesion_safe.planner_configs` for an
adhesion-safe method. YAML anchors in the packaged file share settings among
variants. Edit an anchored setting to change its inheriting variants or
override it under a single planner ID. The path used for each attempt is
recorded in `moveit_performance.yaml`.

Set `adhesion_safe.rrt_seed` to `-1` for wall-clock seeding or an unsigned
32-bit integer for a fixed seed. APF path retiming defaults to enabled.
Use `adhesion_safe.retime_validated_apf_path` and
`adhesion_safe.apf_retiming_budget_s` to control it. The budget is in seconds
and is capped by the planning request's remaining time. The legacy
`rrt_seed`, `retime_validated_apf_path`, and `apf_retiming_budget_s` launch
arguments apply to jobs that use the packaged file.

### Adhesion-safe planner diagnostics

For `adhesion_safe` runs, TrajSim2D evaluates the returned waypoint positions,
velocities, and accelerations with the planner's URDF-based dynamics and contact
solver. `trajectory.csv` includes `adhesion_margin_n`, and `adhesion_failed`
indicates that the margin did not exceed the configured minimum. The sliding
margin includes torsion about the contact normal. Other pipelines use the
simulator's planar evaluator. Build `trajsim2d_ros` with
`adhesion_safe_motion_planning` available to enable this evaluation.

The parallel benchmark, single benchmark, and interactive MoveIt launches
save diagnostics by default. Pass `save_planner_diagnostics:=false` to turn
them off. Each adhesion-safe run that reaches the planner saves
`planner_diagnostics/` beside `moveit_performance.yaml` in its timestamped
result folder.

- `summary.yaml` records the plugin's elapsed planning time in seconds,
  the MoveIt status, joint order, search outcomes, iteration counts, and
  which attempt supplied the returned trajectory. The elapsed time excludes
  writing the files. For MemPBGA, the attempt iteration count sums the
  iterations of its evaluated candidates. The returned trajectory's winning
  gene values are at `selected_attempt.mempbga_winner.parameters`.
- `rrt_trees.csv` contains the start and goal trees for each standalone
  RRT-Connect search, including unsuccessful searches, or the selected
  RRT-Connect candidate for a MemPBGA trajectory. For plotting, group rows
  by goal index, attempt index, and tree, and join each node to its parent
  within that group. The numbered joint columns follow `joint_names` in
  the summary.
- `mempbga_evolution.csv` records evaluated candidates by generation and
  subpopulation. It includes each candidate's step size, iterations, elapsed
  time, success, mechanical-effort cost, and goal distance. Blank scores
  indicate unavailable values. APF goal distance uses joint position, and
  RRT-Connect uses a weighted position, velocity, and acceleration distance.
  A separate column gives the closest start-tree distance for an RRT
  candidate that produced no path.

Goal, attempt, generation, subpopulation, candidate, and node indices are
zero-based.

Set MemPBGA tuning and gene bounds under exact `_MEMPBGA` planner IDs in
`adhesion_safe.planner_configs`. For runs that use the packaged file, the
legacy `mempbga_gene_bounds_file:=/absolute/path/to/genes.yaml` argument
replaces the bundled bounds using the format in [genes.yaml](../example_environments/genes.yaml).
Set the argument to `none` or point it at an empty file to keep every gene
at its baseline value. The following example shows the legacy file format.

```yaml
AS_APF_MEMPBGA:
  mempbga_step_size_min: 0.001
  mempbga_step_size_max: 0.1
  mempbga_n_min: 1.0
  mempbga_n_max: 3.0
  mempbga_k_att_min: 0.8
  mempbga_k_att_max: 1.2

AS_RRT_CONNECT_BESTP_MEMPBGA:
  mempbga_n_closest_acceleration_min: 2
  mempbga_n_closest_acceleration_max: 6
  mempbga_n_closest_acceleration_bits: 3
```

Both bounds are required to activate a gene for that variant. Omit its keys
to retain its baseline value. Equal valid bounds pin the gene to that value.
Step-size bounds are absolute and use the same units as the planner's
`step_size`. Optional bit widths default to 8.

### One-shot direct trajectory test

Start the simulator first so that `/robot_state` and `/goal_pose` are
available:

```bash
ros2 run trajsim2d_ros trajsim2d_node --ros-args -p headless:=true
```

Then start the test node:

```bash
ros2 run trajsim2d_ros direct_trajectory_test_node
```

The test node waits for the first messages on `/robot_state` and `/goal_pose`,
then publishes exactly one `trajectory_msgs/msg/JointTrajectory` message on
`/motion_planner/trajectory`. The trajectory is a direct straight line in
joint configuration space with a smoothstep time profile and zero velocity at
both endpoints. It contains 21 points and takes three seconds by default.

Change the duration or number of points with ROS parameters:

```bash
ros2 run trajsim2d_ros direct_trajectory_test_node --ros-args \
  -p duration:=5.0 \
  -p samples:=31
```

After publishing, the test node stays alive but ignores subsequent state
updates, so it can be stopped with `Ctrl-C`.

To run the simulator with its visualisation enabled instead, omit
`-p headless:=true` from the simulator command.

An environment is loaded through the action using a `.canvas` file produced
by `save_canvas_to_file`. The canvas contains the relative path to its
manipulator URDF; loading the canvas reconstructs both the manipulator and
the scene, so no separate URDF parameter or input is used. Before an
environment is loaded the node reports `VACANT`.
