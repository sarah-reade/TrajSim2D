"""Build the robot semantics and occupancy-box world used by TrajSim2D MoveIt."""

from copy import deepcopy
import xml.etree.ElementTree as ET

import numpy as np
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningSceneWorld
from nav_msgs.msg import OccupancyGrid
from shape_msgs.msg import SolidPrimitive


MAP_FRAME = "map"
BASE_FRAME = "base_link"
COSTMAP_RESOLUTION = 0.05
SCENE_Z_MIN = -0.05
SCENE_Z_MAX = 0.05


def generate_srdf(urdf: str) -> str:
    root = ET.fromstring(urdf)

    links = {
        link.attrib["name"]
        for link in root.findall("link")
    }

    joints = root.findall("joint")

    # Find the root link: a link that is never a joint's child.
    child_links = {
        joint.find("child").attrib["link"]
        for joint in joints
    }

    roots = links - child_links

    if len(roots) != 1:
        raise ValueError(f"Expected one root link, got {roots}")

    base_link = roots.pop()

    # Follow the serial chain from the base.
    current_link = base_link
    chain_joints = []

    while True:
        children = [
            joint for joint in joints
            if joint.find("parent").attrib["link"] == current_link
        ]

        if not children:
            break

        if len(children) != 1:
            raise ValueError(
                f"Expected a serial chain at {current_link}"
            )

        joint = children[0]
        current_link = joint.find("child").attrib["link"]

        if joint.attrib["type"] in ("revolute", "continuous", "prismatic"):
            chain_joints.append(joint)

    if not chain_joints:
        raise ValueError("No movable joints found")

    tip_link = current_link
    robot_name = root.attrib["name"]

    srdf = ET.Element("robot", {"name": robot_name})

    ET.SubElement(
        srdf,
        "virtual_joint",
        {
            "name": "world_joint",
            "type": "fixed",
            "parent_frame": "map",
            "child_link": base_link,
        },
    )

    group = ET.SubElement(srdf, "group", {"name": "manipulator"})
    ET.SubElement(
        group,
        "chain",
        {
            "base_link": base_link,
            "tip_link": tip_link,
        },
    )

    return ET.tostring(srdf, encoding="unicode")


def costmap_to_planning_world(costmap: OccupancyGrid, base_transform, base_frame, z_min, z_max) -> PlanningSceneWorld:
    planning_world = PlanningSceneWorld()

    width = costmap.info.width
    height = costmap.info.height
    resolution = costmap.info.resolution
    origin = costmap.info.origin

    if width == 0 or height == 0 or resolution <= 0.0:
        return planning_world

    # 2D homogeneous transform: base_frame -> map.
    T_map_base = np.asarray(
        base_transform, dtype=float
    ).reshape(3, 3)

    # Inverse transform: map -> base_frame.
    T_base_map = np.linalg.inv(T_map_base)

    data = costmap.data
    occupied_threshold = 50

    # Box height and centre in the planning scene.
    z_min = float(z_min)
    z_max = float(z_max)

    if z_max <= z_min:
        raise ValueError(
            f"Invalid planning scene Z limits: "
            f"z_min={z_min}, z_max={z_max}"
        )

    box_height = z_max - z_min
    box_center_z = (z_min + z_max) / 2.0

    # Costmap origin yaw.
    yaw_origin = 2.0 * np.arctan2(
        origin.orientation.z,
        origin.orientation.w,
    )

    c = np.cos(yaw_origin)
    s = np.sin(yaw_origin)
    R_map_grid = np.array([
        [c, -s],
        [s,  c],
    ])

    # Rotation from map coordinates into base_frame.
    R_base_map = T_base_map[:2, :2]

    # Transform the costmap origin's orientation into base_frame.
    R_base_grid = R_base_map @ R_map_grid
    yaw_base_grid = np.arctan2(
        R_base_grid[1, 0],
        R_base_grid[0, 0],
    )

    qz = float(np.sin(yaw_base_grid / 2.0))
    qw = float(np.cos(yaw_base_grid / 2.0))

    # OccupancyGrid data is row-major: index = y * width + x.
    occupied = [
        data[y * width + x] >= occupied_threshold
        for y in range(height)
        for x in range(width)
    ]

    # Merge contiguous occupied cells into horizontal runs.
    for y in range(height):
        x = 0

        while x < width:
            if not occupied[y * width + x]:
                x += 1
                continue

            start_x = x

            while x < width and occupied[y * width + x]:
                x += 1

            run_width = x - start_x

            # Centre of this run in the costmap grid coordinates.
            p_grid = np.array([
                (start_x + run_width / 2.0) * resolution,
                (y + 0.5) * resolution,
                1.0,
            ])

            # Convert grid position into map coordinates.
            # Include the costmap origin translation.
            p_map = np.array([
                origin.position.x,
                origin.position.y,
            ]) + R_map_grid @ p_grid[:2]

            p_map_h = np.array([
                p_map[0],
                p_map[1],
                1.0,
            ])

            # Convert map position into base_frame coordinates.
            p_base = T_base_map @ p_map_h

            collision = CollisionObject()
            collision.header = deepcopy(costmap.header)
            collision.header.frame_id = base_frame
            collision.id = f"costmap_{start_x}_{y}"

            box = SolidPrimitive()
            box.type = SolidPrimitive.BOX
            box.dimensions = [
                run_width * resolution,
                resolution,
                box_height,
            ]

            pose = Pose()
            pose.position.x = float(p_base[0])
            pose.position.y = float(p_base[1])
            pose.position.z = box_center_z

            pose.orientation.x = 0.0
            pose.orientation.y = 0.0
            pose.orientation.z = qz
            pose.orientation.w = qw

            collision.primitives.append(box)
            collision.primitive_poses.append(pose)
            collision.operation = CollisionObject.ADD

            planning_world.collision_objects.append(collision)

    return planning_world


def create_cost_map(border, obstacles, resolution, frame_id, stamp) -> OccupancyGrid:
    scene_polygons = [
        polygon
        for polygon in [border, *obstacles]
        if polygon is not None
    ]

    points = (
        np.vstack(scene_polygons)
        if scene_polygons
        else np.array([[0.0, 0.0], [1.0, 1.0]])
    )

    minimum = (
        np.floor(points.min(axis=0) / resolution) * resolution
    )
    maximum = (
        np.ceil(points.max(axis=0) / resolution) * resolution
    )

    width = max(
        1,
        int(round((maximum[0] - minimum[0]) / resolution)) + 1,
    )
    height = max(
        1,
        int(round((maximum[1] - minimum[1]) / resolution)) + 1,
    )

    # Cell centres.
    x = minimum[0] + resolution * (np.arange(width) + 0.5)
    y = minimum[1] + resolution * (np.arange(height) + 0.5)

    xx, yy = np.meshgrid(x, y)

    occupied = np.zeros((height, width), dtype=bool)

    # Obstacles.
    for polygon in obstacles:
        if polygon is None or len(polygon) < 3:
            continue

        occupied |= _points_inside_polygon(
            xx,
            yy,
            polygon,
        )

    # Border.
    if border is not None and len(border) >= 2:
        occupied |= _points_near_polygon_boundary(
            xx,
            yy,
            border,
            resolution,
        )

    data = np.full((height, width), -1, dtype=np.int8)
    data[occupied] = 100

    message = OccupancyGrid()
    message.header.stamp = stamp
    message.header.frame_id = frame_id

    message.info.resolution = resolution
    message.info.width = width
    message.info.height = height

    message.info.origin.position.x = float(minimum[0])
    message.info.origin.position.y = float(minimum[1])
    message.info.origin.orientation.w = 1.0

    message.data = data.ravel().tolist()

    return message


def _points_inside_polygon(
    xx: np.ndarray,
    yy: np.ndarray,
    polygon: np.ndarray,
) -> np.ndarray:
    """
    Vectorized ray-casting point-in-polygon test.
    """

    x = xx.ravel()
    y = yy.ravel()

    first = polygon
    second = np.roll(polygon, -1, axis=0)

    x1 = first[:, 0]
    y1 = first[:, 1]
    x2 = second[:, 0]
    y2 = second[:, 1]

    inside = np.zeros(x.shape, dtype=bool)

    for i in range(len(polygon)):
        yi = y1[i]
        yj = y2[i]
        xi = x1[i]
        xj = x2[i]

        crosses = (yi > y) != (yj > y)

        if not np.any(crosses):
            continue

        crossing_x = (
            (xj - xi) * (y[crosses] - yi) / (yj - yi) + xi
        )

        inside[crosses] ^= x[crosses] < crossing_x

    return inside.reshape(xx.shape)


def _points_near_polygon_boundary(
    xx: np.ndarray,
    yy: np.ndarray,
    polygon: np.ndarray,
    resolution: float,
) -> np.ndarray:
    """
    Vectorized test for grid-cell centres near a polygon boundary.
    """

    x = xx.ravel()
    y = yy.ravel()

    near = np.zeros(x.shape, dtype=bool)

    threshold_squared = (resolution * np.sqrt(2.0) * 0.5) ** 2

    first = polygon
    second = np.roll(polygon, -1, axis=0)

    for p1, p2 in zip(first, second):
        dx = p2[0] - p1[0]
        dy = p2[1] - p1[1]

        length_squared = dx * dx + dy * dy

        if length_squared == 0.0:
            distance_squared = (
                (x - p1[0]) ** 2 +
                (y - p1[1]) ** 2
            )
        else:
            projection = (
                (x - p1[0]) * dx +
                (y - p1[1]) * dy
            ) / length_squared

            projection = np.clip(projection, 0.0, 1.0)

            closest_x = p1[0] + projection * dx
            closest_y = p1[1] + projection * dy

            distance_squared = (
                (x - closest_x) ** 2 +
                (y - closest_y) ** 2
            )

        near |= distance_squared <= threshold_squared

        # Avoid doing more work once every cell is classified.
        if near.all():
            break

    return near.reshape(xx.shape)


def gravity_in_base(base_transform):
    """Express simulator gravity in the fixed MoveIt base frame."""
    gravity_xy = base_transform[:2, :2].T @ np.array([0.0, -9.81])
    return [*gravity_xy.tolist(), 0.0]
