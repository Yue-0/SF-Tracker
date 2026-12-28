"""Ground truth geometry of src/simulator/world/map.world and the metrics of Table II of the paper."""
import math
import xml.etree.ElementTree as ElementTree

import numpy as np

SAFE_DISTANCE = 0.4        # m, d_s in the paper
COLLISION_DISTANCE = 0.25  # m, "When the distance was close to 0.25 m, the robot collides"
FOOTPRINT = (0.40, 0.44)   # m, base_link 0.4 x 0.4 plus the wheels, which stick out 0.02 m on each side


def load_boxes(world_file):
    """Return [(x, y, yaw, size_x, size_y)] of the 13 boxes of model 'map', in world coordinates."""
    world = ElementTree.parse(world_file).getroot().find("world")
    sizes = {}
    for link in world.find("model[@name='map']").findall("link"):
        size = link.find("collision/geometry/box/size").text.split()
        sizes[link.get("name")] = (float(size[0]), float(size[1]))
    boxes = []
    for link in world.find("state/model[@name='map']").findall("link"):
        pose = [float(v) for v in link.find("pose").text.split()]
        boxes.append((pose[0], pose[1], pose[5]) + sizes[link.get("name")])
    return boxes


def clearance(points, boxes):
    """Distance from every (x, y) point to the nearest box surface, 0 inside a box."""
    points = np.asarray(points, dtype=float)
    best = np.full(len(points), np.inf)
    for x, y, yaw, size_x, size_y in boxes:
        dx, dy = points[:, 0] - x, points[:, 1] - y
        u = np.abs(math.cos(yaw) * dx + math.sin(yaw) * dy) - size_x / 2
        v = np.abs(math.cos(yaw) * dy - math.sin(yaw) * dx) - size_y / 2
        best = np.minimum(best, np.hypot(np.maximum(u, 0), np.maximum(v, 0)))
    return best


def footprint_clearance(poses, boxes, step=0.02):
    """Smallest distance from the outline of the robot body to a box, for every (x, y, yaw)."""
    half_x, half_y = FOOTPRINT[0] / 2, FOOTPRINT[1] / 2
    xs = np.linspace(-half_x, half_x, int(round(2 * half_x / step)) + 1)
    ys = np.linspace(-half_y, half_y, int(round(2 * half_y / step)) + 1)
    outline = np.array([(x, s * half_y) for x in xs for s in (-1, 1)]
                       + [(s * half_x, y) for y in ys for s in (-1, 1)])
    poses = np.asarray(poses, dtype=float)
    cos, sin = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
    x = poses[:, 0][:, None] + cos * outline[:, 0] - sin * outline[:, 1]
    y = poses[:, 1][:, None] + sin * outline[:, 0] + cos * outline[:, 1]
    flat = clearance(np.column_stack([x.ravel(), y.ravel()]), boxes)
    return flat.reshape(x.shape).min(axis=1)


def line_of_sight(robot, target, boxes, samples=200):
    """True where the straight segment from the robot centre to the target crosses no box."""
    robot, target = np.asarray(robot, dtype=float), np.asarray(target, dtype=float)
    ratio = np.linspace(0, 1, samples)[None, :, None]
    points = robot[:, None, :] * (1 - ratio) + target[:, None, :] * ratio
    flat = clearance(points.reshape(-1, 2), boxes)
    return (flat.reshape(len(robot), samples) > 0).all(axis=1)


def yaw_error(poses, target):
    """|atan2(Y - y, X - x) - yaw| wrapped to [0, pi], eq. (10) of the paper."""
    poses, target = np.asarray(poses, dtype=float), np.asarray(target, dtype=float)
    wanted = np.arctan2(target[:, 1] - poses[:, 1], target[:, 0] - poses[:, 0])
    return np.abs((wanted - poses[:, 2] + np.pi) % (2 * np.pi) - np.pi)
