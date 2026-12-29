"""Calculate the static attachment width for a vertical mount at zero joint positions."""

import argparse
import math
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np


GRAVITY = 9.81


def numbers(text, label, count=None):
    try:
        values = [float(value) for value in text.split()]
    except ValueError as error:
        raise ValueError(f"{label} must contain numbers") from error
    if not values or (count is not None and len(values) != count):
        raise ValueError(f"{label} has the wrong number of values")
    if not all(math.isfinite(value) for value in values):
        raise ValueError(f"{label} must contain finite values")
    return values


def origin_xyz(origin):
    return np.array(numbers(origin.get("xyz", "0 0 0"), "origin xyz", 3))


def joint_transform(origin):
    transform = np.eye(4)
    if origin is None:
        return transform
    transform[:3, 3] = origin_xyz(origin)
    roll, pitch, yaw = numbers(origin.get("rpy", "0 0 0"), "joint origin rpy", 3)
    sr, sp, sy = map(math.sin, (roll, pitch, yaw))
    cr, cp, cy = map(math.cos, (roll, pitch, yaw))
    # URDF roll, pitch, and yaw compose as Rz(yaw) @ Ry(pitch) @ Rx(roll).
    transform[:3, :3] = [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
    return transform


def link_transforms(robot, links):
    children = {name: [] for name in links}
    child_links = set()
    for joint in robot.findall("joint"):
        parent_element, child_element = joint.find("parent"), joint.find("child")
        parent = parent_element.get("link") if parent_element is not None else None
        child = child_element.get("link") if child_element is not None else None
        if parent not in links or child not in links or child in child_links:
            raise ValueError(f"Invalid link references for joint {joint.get('name', '')!r}")
        mimic = joint.find("mimic")
        if mimic is not None and numbers(mimic.get("offset", "0"), "mimic offset", 1)[0] != 0:
            raise ValueError(f"Joint {joint.get('name', '')!r} has a nonzero mimic offset")
        children[parent].append((child, joint_transform(joint.find("origin"))))
        child_links.add(child)

    roots = links.keys() - child_links
    if len(roots) != 1:
        raise ValueError("URDF must have exactly one root link")
    root = roots.pop()
    transforms = {root: np.eye(4)}
    pending = [root]
    while pending:
        parent = pending.pop()
        for child, transform in children[parent]:
            transforms[child] = transforms[parent] @ transform
            pending.append(child)
    if len(transforms) != len(links):
        raise ValueError("URDF links must form a connected tree")
    return root, transforms


def mass_properties(robot, links, root):
    inertials = {name: link.find("inertial") for name, link in links.items()}
    metadata = robot.find("trajsim2d")
    if metadata is not None and all(inertial is None for inertial in inertials.values()):
        lengths = numbers(metadata.findtext("link_lengths", ""), "TrajSim2D link_lengths")
        masses = numbers(metadata.findtext("link_masses", ""), "TrajSim2D link_masses", len(lengths) + 1)
        base_offset = numbers(metadata.findtext("base_offset", ""), "TrajSim2D base_offset", 1)[0]
        names = [root, *(f"link_{index}" for index in range(1, len(lengths) + 1))]
        if len(set(names)) != len(names) or any(name not in links for name in names):
            raise ValueError("TrajSim2D metadata does not match the URDF links")
        if base_offset < 0 or any(length <= 0 for length in lengths):
            raise ValueError("TrajSim2D link lengths must be positive and the base offset nonnegative")
        for name, mass, length in zip(names, masses, [base_offset, *lengths]):
            yield name, mass, np.array([0.0, length / 2, 0.0])
        return

    for name, inertial in inertials.items():
        if inertial is None:
            continue
        element = inertial.find("mass")
        mass = numbers(element.get("value", "") if element is not None else "", f"mass of {name}", 1)[0]
        origin = inertial.find("origin")
        yield name, mass, origin_xyz(origin) if origin is not None else np.zeros(3)


def attachment_point(robot, root, transforms):
    contacts = robot.findall("./end_effector[@type='magnetic']")
    if not contacts:
        return transforms[root][:3, 3]
    if len(contacts) != 1:
        raise ValueError("URDF must identify a single magnetic attachment for this calculation")
    contact = contacts[0]
    link = contact.findtext("link", "").strip()
    if link not in transforms:
        raise ValueError(f"Magnetic attachment references unknown link {link!r}")
    origin = contact.find("offset/origin")
    offset = origin_xyz(origin) if origin is not None else np.zeros(3)
    transform = transforms[link]
    return transform[:3, :3] @ offset + transform[:3, 3]


def calculate_ee_properties(urdf_path, gravity_direction=(-1.0, 0.0, 0.0)):
    """Return (weight in N, tipping torque in N m, minimum attachment width in m)."""
    if len(gravity_direction) != 3:
        raise ValueError("Gravity direction must contain three components")
    direction_length = math.hypot(*gravity_direction)
    if not math.isfinite(direction_length) or direction_length == 0:
        raise ValueError("Gravity direction must be finite and nonzero")
    gravity = (np.asarray(gravity_direction) / direction_length) * GRAVITY

    robot = ET.parse(urdf_path).getroot()
    if robot.tag != "robot":
        raise ValueError("Expected a URDF robot element")
    link_elements = robot.findall("link")
    links = {link.get("name"): link for link in link_elements}
    if not links or not all(links) or len(links) != len(link_elements):
        raise ValueError("URDF link names must be present and unique")
    root, transforms = link_transforms(robot, links)
    attachment = attachment_point(robot, root, transforms)

    total_mass = 0.0
    moment = np.zeros(3)
    for link, mass, center in mass_properties(robot, links, root):
        if mass < 0:
            raise ValueError(f"Mass of {link!r} must be nonnegative")
        transform = transforms[link]
        center_in_base = transform[:3, :3] @ center + transform[:3, 3]
        moment += np.cross(center_in_base - attachment, mass * gravity)
        total_mass += mass

    weight = total_mass * GRAVITY
    if not math.isfinite(weight) or weight <= 0:
        raise ValueError("Robot weight must be finite and positive")
    tipping_torque = math.hypot(*moment)
    width = 2 * (tipping_torque / weight)
    if not math.isfinite(width):
        raise ValueError("Calculated attachment width is not finite")
    return weight, tipping_torque, width


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("urdf", type=Path, help="Path to the robot URDF")
    parser.add_argument(
        "--gravity-direction", nargs=3, type=float, metavar=("X", "Y", "Z"),
        default=(-1.0, 0.0, 0.0), help="Gravity direction in the root link frame (default: -1 0 0)",
    )
    args = parser.parse_args()
    try:
        weight, torque, width = calculate_ee_properties(args.urdf, args.gravity_direction)
    except (OSError, ET.ParseError, ValueError) as error:
        parser.error(str(error))
    print(f"Robot weight: {weight:.6f} N")
    print(f"Static tipping torque: {torque:.6f} N·m")
    print(f"Minimum ee_width: {width:.6f} m")


if __name__ == "__main__":
    main()
