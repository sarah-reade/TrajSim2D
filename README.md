# TrajSim2D
TrajSim2D is a 2D testbed for trajectory algorithms of planar robot manipulators with N-DoF revolute joints, running in ROS 2. It generates random obstacle-rich environments, publishes joint states, base wrenches, obstacle point clouds, and costmaps, and supports trajectory testing, collision-free pose sampling, and visualisation.
```
═════════════════════════════════════════════════════════════════════════════════════
║                                                                                   ║
║           _____ _    _ _____  _____  ______ _   _ _______ _      __     __        ║
║          / ____| |  | |  __ \|  __ \|  ____| \ | |__   __| |     \ \   / /        ║
║         | |    | |  | | |__) | |__) | |__  |  \| |  | |  | |      \ \_/ /         ║
║         | |    | |  | |  _  /|  _  /|  __| | . ` |  | |  | |       \   /          ║
║         | |____| |__| | | \ \| | \ \| |____| |\  |  | |  | |____    | |           ║
║          \_____|\____/|_|  \_\_|  \_\______|_| \_|  |_|  |______|   |_|           ║
║                                                                                   ║
║                     _    _ _   _ _____  ______ _____                              ║
║                    | |  | | \ | |  __ \|  ____|  __ \                             ║
║                    | |  | |  \| | |  | | |__  | |__) |                            ║
║                    | |  | | . ` | |  | |  __| |  _  /                             ║
║                    | |__| | |\  | |__| | |____| | \ \                             ║
║                     \____/|_| \_|_____/|______|_|  \_\                            ║
║                                                                                   ║
║    _____  ________      ________ _      ____  _____  __  __ ______ _   _ _______  ║
║   |  __ \|  ____\ \    / /  ____| |    / __ \|  __ \|  \/  |  ____| \ | |__   __| ║
║   | |  | | |__   \ \  / /| |__  | |   | |  | | |__) | \  / | |__  |  \| |  | |    ║
║   | |  | |  __|   \ \/ / |  __| | |   | |  | |  ___/| |\/| |  __| | . ` |  | |    ║
║   | |__| | |____   \  /  | |____| |___| |__| | |    | |  | | |____| |\  |  | |    ║
║   |_____/|______|   \/   |______|______\____/|_|    |_|  |_|______|_| \_|  |_|    ║
║                                                                                   ║
═════════════════════════════════════════════════════════════════════════════════════
```
## Parallel benchmark dashboard

From the repository root with the ROS workspace sourced, run

```bash
ros2 launch trajsim2d_ros trajsim2d_moveit_benchmark_parallel.launch.py \
  config:="$PWD/example_environments/benchmarks_12_domains.yaml"
```

The launcher prints a local dashboard link and opens it on desktop sessions.
Use `dashboard:=file` to open it yourself or `dashboard:=false` to disable it.
Each run has its own folder under `~/Downloads/TrajSim2D/` so sandboxed
browsers can read the dashboard and its live updates together. The HTML file
also contains a snapshot of the jobs at the last job start, exit or shutdown.

Each row represents a YAML job with its own ROS domain. All domains start in
parallel. Within each job, each environment and planner combination runs
`repeats` times. The footer counts those individual attempts, including queued
work. Job time includes startup and shutdown. Attempt time measures the current
or most recent MoveIt request. The shared `planning_time` limits planning per
request. A job can finish normally with unsuccessful plans.
