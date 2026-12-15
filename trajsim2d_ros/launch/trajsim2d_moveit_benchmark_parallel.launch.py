"""Run one benchmark launch per job in an independent ROS domain."""

import json
import math
import shutil
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def _string_list(value):
    return (
        isinstance(value, list)
        and bool(value)
        and all(isinstance(item, str) and item.strip() for item in value)
    )


def _load_config(path):
    with path.open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict):
        raise ValueError("Benchmark config must be a YAML mapping")

    planning_time = config.get("planning_time")
    if (
        type(planning_time) not in (int, float)
        or not math.isfinite(planning_time)
        or planning_time <= 0
    ):
        raise ValueError("planning_time must be a finite positive number of seconds")
    repeats = config.get("repeats")
    if type(repeats) is not int or not 1 <= repeats <= 2**63 - 1:
        raise ValueError("repeats must be a positive ROS integer")
    jobs = config.get("jobs")
    if not isinstance(jobs, list) or not jobs:
        raise ValueError("jobs must be a non-empty list")

    resolved_jobs = []
    for index, job in enumerate(jobs, start=1):
        if not isinstance(job, dict) or not _string_list(job.get("environments")):
            raise ValueError(f"Job {index} must have a non-empty environments list")
        planners = job.get("planners")
        if not isinstance(planners, dict) or not planners or not all(
            isinstance(pipeline, str) and pipeline.strip() and _string_list(ids)
            for pipeline, ids in planners.items()
        ):
            raise ValueError(f"Job {index} must map pipelines to non-empty planner lists")

        environments = []
        for filename in job["environments"]:
            environment = (path.parent / Path(filename).expanduser()).resolve()
            if not environment.is_file():
                raise ValueError(f"Job {index} environment file does not exist: {environment}")
            environments.append(str(environment))
        resolved_jobs.append({"environments": environments, "planners": planners})

    return float(planning_time), repeats, resolved_jobs


def _launch_jobs(context):
    path = Path(LaunchConfiguration("config").perform(context)).expanduser().absolute()
    planning_time, repeats, jobs = _load_config(path)
    base_domain = int(LaunchConfiguration("base_domain_id").perform(context))
    last_domain = base_domain + len(jobs) - 1
    if not 0 <= base_domain <= last_domain <= 101:
        raise ValueError(
            f"ROS domains {base_domain} through {last_domain} must be within 0–101"
        )

    ros2 = shutil.which("ros2")
    if ros2 is None:
        raise RuntimeError("ros2 is required to start the benchmark jobs")
    results_folder = LaunchConfiguration("results_folder").perform(context)
    save_planner_diagnostics = LaunchConfiguration("save_planner_diagnostics").perform(context)
    gene_bounds_file = LaunchConfiguration("mempbga_gene_bounds_file").perform(context)
    retime_apf = LaunchConfiguration("retime_validated_apf_path").perform(context)
    retiming_budget = LaunchConfiguration("apf_retiming_budget_s").perform(context)
    rrt_seed = LaunchConfiguration("rrt_seed").perform(context)
    shared_args = [
        f"rrt_seed:={rrt_seed}",
        f"planning_time:={planning_time}",
        f"repeats:={repeats}",
        f"save_planner_diagnostics:={save_planner_diagnostics}",
        f"retime_validated_apf_path:={retime_apf}",
        f"apf_retiming_budget_s:={retiming_budget}",
    ]
    if results_folder:
        shared_args.append(f"results_folder:={results_folder}")
    if gene_bounds_file and gene_bounds_file != "none":
        gene_bounds_file = str(Path(gene_bounds_file).expanduser().absolute())
    shared_args.append(f"mempbga_gene_bounds_file:={gene_bounds_file or 'none'}")

    remaining = len(jobs)
    failures = []

    def job_exited(label, event, context):
        nonlocal remaining
        if context.is_shutdown:
            return []
        remaining -= 1
        if event.returncode != 0:
            failures.append(f"{label} exited with code {event.returncode}")
        if remaining == 0 and failures:
            raise RuntimeError("Benchmark jobs failed: " + "; ".join(failures))
        if event.returncode != 0:
            return [LogInfo(msg=failures[-1])]
        return [LogInfo(msg=f"{label} finished")]

    actions = []
    for index, job in enumerate(jobs, start=1):
        domain = base_domain + index - 1
        label = f"Job {index} (ROS domain {domain})"
        actions.extend([
            LogInfo(msg=f"Starting {label}"),
            ExecuteProcess(
                cmd=[
                    ros2, "launch", "--noninteractive", "trajsim2d_ros",
                    "trajsim2d_moveit_benchmark.launch.py",
                    f"benchmark_job:={json.dumps(job)}",
                    *shared_args,
                ],
                name=f"benchmark_job_{index}_domain_{domain}",
                additional_env={"ROS_DOMAIN_ID": str(domain)},
                output="screen",
                on_exit=lambda event, context, label=label: job_exited(label, event, context),
                sigterm_timeout="20",
            ),
        ])
    return actions


def generate_launch_description():
    package_dir = Path(__file__).resolve().parents[1]
    genes_file = package_dir / "config" / "genes.yaml"
    if not genes_file.is_file():
        genes_file = package_dir.parent / "example_environments" / "genes.yaml"

    return LaunchDescription([
        DeclareLaunchArgument("config", description="YAML file containing benchmark jobs"),
        DeclareLaunchArgument("base_domain_id", default_value="1"),
        DeclareLaunchArgument("results_folder", default_value=""),
        DeclareLaunchArgument("save_planner_diagnostics", default_value="true"),
        DeclareLaunchArgument("mempbga_gene_bounds_file", default_value=str(genes_file)),
        DeclareLaunchArgument("rrt_seed", default_value="-1", description="RRT seed, or -1 for wall-clock seeding"),
        DeclareLaunchArgument("retime_validated_apf_path", default_value="true"),
        DeclareLaunchArgument("apf_retiming_budget_s", default_value="2.5"),
        OpaqueFunction(function=_launch_jobs),
    ])
