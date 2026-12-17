"""Evaluate MoveIt waypoints with the adhesion-safe planner's native model."""

from io import StringIO
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix
import numpy as np
import yaml

from trajsim2d_core.calculations import AdhesionEvaluation


def evaluate_adhesion(message, config_dir: Path, planner_id: str) -> AdhesionEvaluation:
    config = yaml.safe_load((config_dir / "adhesion_safe_planning.yaml").read_text(encoding="utf-8"))
    urdf = Path(config["urdf_path"]) if config.get("urdf_path") else config_dir / "robot.urdf"
    contacts = ET.parse(urdf).findall("./end_effector[@type='magnetic']")
    if len(contacts) != 1:
        raise ValueError("TrajSim2D adhesion evaluation requires one magnetic contact")
    contact = contacts[0]
    origin = contact.find("offset/origin")
    origin_attributes = {} if origin is None else origin.attrib
    properties = [float(contact.findtext(name, "nan")) for name in ("adhesion", "ee_width", "friction")]
    if not np.isfinite(properties).all() or any(value <= 0 for value in properties):
        raise ValueError("Magnetic contact requires positive adhesion, ee_width, and friction")
    gravity = config["gravity"]
    if len(gravity) != 3 or not np.isfinite(gravity).all():
        raise ValueError("Adhesion evaluation requires a finite three-component gravity vector")

    planner_id = planner_id or "AS_RRT_CONNECT"
    settings = config["planner_configs"]
    threshold = config["minimum_adhesion"]
    for name in (planner_id.removesuffix("_MEMPBGA"), planner_id):
        threshold = settings.get(name, {}).get("minimum_adhesion", threshold)
    if not np.isfinite(threshold) or threshold < 0:
        raise ValueError("Adhesion evaluation requires a finite nonnegative minimum margin")

    joint_count = len(message.joint_names)
    states = []
    for point in message.points:
        fields = (point.positions, point.velocities, point.accelerations)
        if any(len(values) != joint_count for values in fields):
            raise ValueError("Adhesion evaluation requires position, velocity, and acceleration at every waypoint")
        states.append(np.concatenate(fields))

    header = "\n".join((
        f"{joint_count} {len(states)}",
        " ".join(message.joint_names),
        " ".join(map(str, gravity)),
        " ".join((
            contact.findtext("link", "").strip(), *map(str, properties),
            origin_attributes.get("xyz", "0 0 0"), origin_attributes.get("rpy", "0 0 0"),
        )),
    ))
    payload = StringIO()
    np.savetxt(payload, states, header=header, comments="")
    executable = Path(get_package_prefix("trajsim2d_ros")) / "lib/trajsim2d_ros/evaluate_adhesion"
    if not executable.is_file():
        raise RuntimeError("Rebuild trajsim2d_ros with adhesion_safe_motion_planning to evaluate adhesion")
    result = subprocess.run(
        [str(executable), str(urdf)], input=payload.getvalue(), capture_output=True, text=True,
    )
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or f"Adhesion evaluator exited with code {result.returncode}")
    values = np.loadtxt(StringIO(result.stdout), ndmin=2)
    if values.shape != (len(states), 7) or not np.isfinite(values).all():
        raise ValueError("Unexpected output from the adhesion evaluator")
    return AdhesionEvaluation(values[:, :3], values[:, 3:6], values[:, 6], float(threshold))
