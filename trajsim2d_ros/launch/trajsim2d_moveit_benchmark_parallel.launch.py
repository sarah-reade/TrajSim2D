"""Run one benchmark launch per job in an independent ROS domain."""

import json
import math
import os
import shutil
import subprocess
import threading
import time
import webbrowser
from functools import partial
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.logging import launch_config
from launch.event_handlers import OnProcessStart, OnShutdown
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.substitutions import LaunchConfiguration
from trajsim2d_ros.moveit_defaults import load_planner_config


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
    run_until_success = config.get("run_until_success", False)
    if not isinstance(run_until_success, bool):
        raise ValueError("run_until_success must be a YAML boolean")
    jobs = config.get("jobs")
    if not isinstance(jobs, list) or not jobs:
        raise ValueError("jobs must be a non-empty list")

    resolved_jobs = []
    validated_planner_files = set()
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
        planner_file = ""
        if "planner_config_file" in job:
            filename = job["planner_config_file"]
            if not isinstance(filename, str) or not filename.strip():
                raise ValueError(f"{path}: job {index} planner_config_file must be a non-empty path")
            planner_file = str((path.parent / Path(filename).expanduser()).resolve())
        if planner_file not in validated_planner_files:
            try:
                load_planner_config(planner_file)
            except ValueError as exc:
                raise ValueError(f"{path}: job {index} planner configuration: {exc}") from exc
            validated_planner_files.add(planner_file)
        resolved_job = {"environments": environments, "planners": planners}
        if planner_file:
            resolved_job["planner_config_file"] = planner_file
        for field in ("max_velocity_scaling_factor", "max_acceleration_scaling_factor"):
            if field in job:
                factor = job[field]
                if type(factor) not in (int, float) or not 0 < factor <= 1:
                    raise ValueError(f"{path}: job {index} {field} must be a number in (0, 1]")
                resolved_job[field] = float(factor)
        resolved_jobs.append(resolved_job)

    return float(planning_time), repeats, run_until_success, resolved_jobs


class HostMetrics:
    """Sample system-wide utilization independently of the ROS launch loop."""

    def __init__(self, page):
        self.path = page.with_name("metrics.js")
        self.previous_cpu = None
        self.nvidia_smi = shutil.which("nvidia-smi")
        self.gpu_files = sorted(Path("/sys/class/drm").glob("card*/device/gpu_busy_percent"))
        self.stop_event = threading.Event()

    def cpu(self):
        try:
            with Path("/proc/stat").open() as stream:
                ticks = list(map(int, stream.readline().split()[1:9]))
            total = sum(ticks)
            idle = ticks[3] + ticks[4]
        except (OSError, ValueError, IndexError):
            return None
        previous = self.previous_cpu
        self.previous_cpu = (total, idle)
        if previous is not None and total > previous[0]:
            busy = 100 * (1 - (idle - previous[1]) / (total - previous[0]))
            return round(max(0, min(100, busy)), 1)
        return None

    def ram(self):
        try:
            fields = {}
            for line in Path("/proc/meminfo").read_text().splitlines():
                key, value = line.split(":", 1)
                if key in ("MemTotal", "MemAvailable"):
                    fields[key] = int(value.split()[0])
            total = fields["MemTotal"]
            used = total - fields["MemAvailable"]
            return dict(used=used * 1024, total=total * 1024)
        except (OSError, ValueError, KeyError, IndexError):
            return None

    def gpus(self):
        readings = []
        for path in self.gpu_files:
            try:
                busy = int(path.read_text())
            except (OSError, ValueError):
                continue
            if 0 <= busy <= 100:
                readings.append(dict(name=path.parent.parent.name, busy=busy))
        if self.nvidia_smi:
            try:
                result = subprocess.run(
                    [self.nvidia_smi, "--query-gpu=name,utilization.gpu",
                     "--format=csv,noheader,nounits"],
                    capture_output=True, text=True, timeout=1, check=True,
                )
            except (OSError, subprocess.SubprocessError):
                return readings
            for line in result.stdout.splitlines():
                name, _, value = line.rpartition(",")
                if value.strip().isdigit() and int(value) <= 100:
                    readings.append(dict(name=name.strip(), busy=int(value)))
        return readings

    def sample(self):
        return dict(cpu=self.cpu(), ram=self.ram(), gpus=self.gpus(), time=time.time())

    def run(self):
        temp = self.path.with_suffix(".tmp")
        while not self.stop_event.is_set():
            sample = self.sample()
            if self.stop_event.is_set():
                break
            try:
                temp.write_text("hostMetrics = " + json.dumps(sample) + ";", encoding="utf-8")
                temp.replace(self.path)
            except OSError:
                # Dashboard files may be moved or removed during a run.
                return
            self.stop_event.wait(2)


class Dashboard:
    """Publish local snapshots in a separate directory for each benchmark run."""

    def __init__(self, directory, config, jobs, base_domain, repeats, planning_time):
        directory.mkdir(parents=True, exist_ok=True)
        self.page = directory / "index.html"
        self.rows = []
        default_file = None
        for index, job in enumerate(jobs):
            planner_file = job.get("planner_config_file")
            if not planner_file:
                if default_file is None:
                    default_file, _ = load_planner_config()
                planner_file = default_file
            planners = [f"{pipeline}/{name}" for pipeline, names in job["planners"].items()
                        for name in names]
            self.rows.append(dict(
                domain=base_domain + index, state="Queued", start=None, end=None,
                environments=job["environments"], planners=planners,
                parameters=Path(planner_file).as_uri(),
            ))
            self.progress_path(index).write_text("", encoding="utf-8")
        self.data = dict(config=config.as_uri(), repeats=repeats, limit=planning_time, jobs=self.rows)
        self.template = Path(__file__).resolve().with_name("benchmark.html").read_text(encoding="utf-8")
        self.save()
        self.metrics = HostMetrics(self.page)

    def progress_path(self, index):
        return self.page.parent / f"job-{index}.js"

    def save(self):
        temp = self.page.with_name("jobs.tmp")
        temp.write_text("benchmark = " + json.dumps(self.data) + ";", encoding="utf-8")
        temp.replace(self.page.with_name("jobs.js"))
        # Keep a usable snapshot even when a browser can only read index.html.
        progress = []
        for index in range(len(self.rows)):
            try:
                data = self.progress_path(index).read_text(encoding="utf-8")
                progress.append(json.loads(data.partition(" = ")[2].rstrip(";")) if data else {})
            except (OSError, ValueError):
                progress.append({})
        snapshot = json.dumps(dict(benchmark=self.data, progress=progress)).replace("<", r"\u003c")
        temp.write_text(self.template.replace("/*SNAPSHOT*/null", snapshot), encoding="utf-8")
        temp.replace(self.page)

    def update(self):
        try:
            self.save()
        except OSError as exc:
            return [LogInfo(msg=f"Could not refresh benchmark dashboard: {exc}")]

    def started(self, index, event, context):
        if not context.is_shutdown:
            self.rows[index].update(state="Running", start=time.time())
            return self.update()

    def finished(self, index, code):
        self.rows[index].update(state="Failed" if code else "Finished", end=time.time(), code=code)
        if all(row["end"] is not None for row in self.rows):
            self.metrics.stop_event.set()
        return self.update() or []

    def shutdown(self, event, context):
        self.metrics.stop_event.set()
        for row in self.rows:
            if row["end"] is None:
                row.update(state="Stopped", end=time.time())
        return self.update()


def _launch_jobs(context):
    path = Path(LaunchConfiguration("config").perform(context)).expanduser().absolute()
    planning_time, repeats, run_until_success, jobs = _load_config(path)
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
    shared_args = [
        f"planning_time:={planning_time}",
        f"repeats:={repeats}",
        f"run_until_success:={str(run_until_success).lower()}",
        f"save_planner_diagnostics:={save_planner_diagnostics}",
    ]
    if results_folder:
        shared_args.append(f"results_folder:={results_folder}")

    legacy_args = []
    for name in ("rrt_seed", "retime_validated_apf_path", "apf_retiming_budget_s"):
        value = LaunchConfiguration(name).perform(context)
        if value:
            legacy_args.append(f"{name}:={value}")
    gene_bounds_file = LaunchConfiguration("mempbga_gene_bounds_file").perform(context)
    if gene_bounds_file and gene_bounds_file != "none":
        gene_bounds_file = str(Path(gene_bounds_file).expanduser().absolute())
    if gene_bounds_file:
        legacy_args.append(f"mempbga_gene_bounds_file:={gene_bounds_file}")

    remaining = len(jobs)
    failures = []

    actions = []
    dashboard = None
    mode = LaunchConfiguration("dashboard").perform(context)
    if mode != "false":
        try:
            # Flatpak browsers can normally read Downloads, but not ~/.ros/log.
            directory = Path.home() / "Downloads" / "TrajSim2D" / Path(launch_config.log_dir).name
            dashboard = Dashboard(directory, path, jobs,
                                  base_domain, repeats, planning_time)
        except OSError as exc:
            actions.append(LogInfo(msg=f"Dashboard unavailable: {exc}"))
        else:
            threading.Thread(target=dashboard.metrics.run, daemon=True).start()
            url = dashboard.page.as_uri()
            actions.extend([LogInfo(msg=f"Benchmark dashboard: {url}"),
                            RegisterEventHandler(OnShutdown(on_shutdown=dashboard.shutdown))])
            if mode == "true" and (os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY")):
                threading.Thread(target=webbrowser.open, args=(url,), daemon=True).start()

    def job_exited(index, label, event, context):
        nonlocal remaining
        if context.is_shutdown:
            return []
        messages = dashboard.finished(index, event.returncode) if dashboard else []
        remaining -= 1
        if event.returncode != 0:
            failures.append(f"{label} exited with code {event.returncode}")
        if remaining == 0 and failures:
            raise RuntimeError("Benchmark jobs failed: " + "; ".join(failures))
        if event.returncode != 0:
            return messages + [LogInfo(msg=failures[-1])]
        return messages + [LogInfo(msg=f"{label} finished")]

    for index, job in enumerate(jobs, start=1):
        domain = base_domain + index - 1
        label = f"Job {index} (ROS domain {domain})"
        planner_file = job.get("planner_config_file")
        planner_args = [f"planner_config_file:={planner_file}"] if planner_file else legacy_args
        planner_source = planner_file or "the packaged planner configuration"
        env = {"ROS_DOMAIN_ID": str(domain)}
        if dashboard:
            env["TRAJSIM_PROGRESS_FILE"] = str(dashboard.progress_path(index - 1))
        process = ExecuteProcess(
            cmd=[
                ros2, "launch", "--noninteractive", "trajsim2d_ros",
                "trajsim2d_moveit_benchmark.launch.py",
                f"benchmark_job:={json.dumps(job)}",
                *shared_args,
                *planner_args,
            ],
            name=f"benchmark_job_{index}_domain_{domain}",
            additional_env=env,
            output="screen",
            on_exit=partial(job_exited, index - 1, label),
            sigterm_timeout="20",
        )
        if dashboard:
            actions.append(RegisterEventHandler(OnProcessStart(
                target_action=process, on_start=partial(dashboard.started, index - 1),
            )))
        actions.extend([LogInfo(msg=f"Starting {label} with {planner_source}"), process])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config", description="YAML file containing benchmark jobs"),
        DeclareLaunchArgument("dashboard", default_value="true", choices=["true", "file", "false"],
                              description="Open live dashboard, write it only, or disable it"),
        DeclareLaunchArgument("base_domain_id", default_value="1"),
        DeclareLaunchArgument("results_folder", default_value=""),
        DeclareLaunchArgument("save_planner_diagnostics", default_value="true"),
        DeclareLaunchArgument("mempbga_gene_bounds_file", default_value=""),
        DeclareLaunchArgument("rrt_seed", default_value="", description="RRT seed, or -1 for wall-clock seeding"),
        DeclareLaunchArgument("retime_validated_apf_path", default_value=""),
        DeclareLaunchArgument("apf_retiming_budget_s", default_value=""),
        OpaqueFunction(function=_launch_jobs),
    ])
