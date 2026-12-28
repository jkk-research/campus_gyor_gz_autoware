#!/usr/bin/env python3
"""The traffic of campus_gyor_gz as what Autoware detects, in place of its dummy perception.

  in   /<vehicle>/ground_truth/objects                  vision_msgs/Detection3DArray, true boxes around the car
       /localization/kinematic_state                    nav_msgs/Odometry
  out  /perception/object_recognition/detection/objects autoware_perception_msgs/DetectedObjects: tracking and
                                                        prediction are left to Autoware
       /perception/obstacle_segmentation/pointcloud     sensor_msgs/PointCloud2, outlines of the boxes (base_link)
       /perception/occupancy_grid_map/map               nav_msgs/OccupancyGrid, free but for the boxes (map)

Without traffic all three are sent empty, the planner waits for them.
"""
import math
from array import array

import numpy as np
import rclpy
from autoware_perception_msgs.msg import (DetectedObject, DetectedObjectKinematics, DetectedObjects,
                                          ObjectClassification, Shape)
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from vision_msgs.msg import Detection3DArray

CELL, HALF = 0.5, 75.0        # [m] resolution and half of the side of the occupancy grid
SPACING = 0.25                # [m] between the points on a box
HEIGHTS = 0.3, 0.8, 1.3       # [m] above its lower edge
QUIET = 0.15                  # [s] without ground truth before something empty is sent


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def footprint(length, width):
    """Points on the base area of a box, the outline first, and how many of them are the outline."""
    x, y = (np.linspace(-s / 2, s / 2, int(math.ceil(s / SPACING)) + 1) for s in (length, width))
    p = np.stack(np.meshgrid(x, y), -1).reshape(-1, 2)
    edge = (abs(abs(p[:, 0]) - length / 2) < 1e-6) | (abs(abs(p[:, 1]) - width / 2) < 1e-6)
    return np.vstack([p[edge], p[~edge]]), int(edge.sum())


class AutowarePerception(Node):
    def __init__(self):
        super().__init__('autoware_perception')
        car = self.declare_parameter('vehicle', 'lexus3').value
        self.ego, self.sent, self.seen = None, -math.inf, {}
        self.objects = self.create_publisher(DetectedObjects, '/perception/object_recognition/detection/objects', 1)
        self.cloud = self.create_publisher(PointCloud2, '/perception/obstacle_segmentation/pointcloud', 1)
        self.grid = self.create_publisher(OccupancyGrid, '/perception/occupancy_grid_map/map', 1)
        self.create_subscription(Detection3DArray, f'/{car}/ground_truth/objects', self.on_objects, 5)
        self.create_subscription(Odometry, '/localization/kinematic_state', self.on_ego, 5)

    def on_ego(self, msg):
        self.ego, t = msg, seconds(msg.header.stamp)
        if not 0 <= t - self.sent < QUIET:
            self.publish(msg.header.stamp, [])

    def on_objects(self, msg):
        if self.ego is not None:
            self.publish(msg.header.stamp, msg.detections)

    def publish(self, stamp, detections):
        self.sent = t = seconds(stamp)
        p = self.ego.pose.pose.position
        ego, R_ego = np.array([p.x, p.y, p.z]), matrix(self.ego.pose.pose.orientation)
        out = DetectedObjects()
        out.header.stamp, out.header.frame_id = stamp, 'map'
        grid = np.zeros((int(2 * HALF / CELL),) * 2, np.int8)
        corner = np.floor((ego[:2] - HALF) / CELL) * CELL
        points, seen = [np.zeros((0, 3))], {}
        for d in detections:
            size, c = d.bbox.size, d.bbox.center.position
            centre, R = np.array([c.x, c.y, c.z]), matrix(d.bbox.center.orientation)
            yaw = math.atan2(R[1, 0], R[0, 0])
            seen[d.id] = t, centre, yaw
            out.objects.append(self.detected(d, R, seen[d.id], self.seen.get(d.id)))

            base, edge = footprint(size.x, size.y)
            for h in HEIGHTS:
                if h < size.z:
                    points.append(centre + np.c_[base[:edge], np.full(edge, h - size.z / 2)] @ R.T)
            i = np.floor((centre[:2] + base @ R[:2, :2].T - corner) / CELL).astype(int)
            i = i[((i >= 0) & (i < len(grid))).all(1)]
            grid[i[:, 1], i[:, 0]] = 100
        self.seen = seen
        self.objects.publish(out)

        cloud = PointCloud2(height=1, point_step=12, is_dense=True)
        cloud.header.stamp, cloud.header.frame_id = stamp, 'base_link'
        cloud.fields = [PointField(name=n, offset=4 * k, datatype=PointField.FLOAT32, count=1) for k, n in enumerate('xyz')]
        xyz = ((np.vstack(points) - ego) @ R_ego).astype(np.float32)
        cloud.width, cloud.row_step = len(xyz), 12 * len(xyz)
        cloud.data = array('B', xyz.tobytes())
        self.cloud.publish(cloud)

        free = OccupancyGrid(header=out.header)
        free.info.resolution, free.info.map_load_time = CELL, stamp
        free.info.height, free.info.width = grid.shape
        free.info.origin.position.x, free.info.origin.position.y = (float(q) for q in corner)
        free.info.origin.position.z, free.info.origin.orientation.w = float(ego[2]), 1.0
        free.data = array('b', grid.tobytes())
        self.grid.publish(free)

    @staticmethod
    def detected(d, R, now, before):
        o = DetectedObject(existence_probability=1.0)
        kind = d.results[0].hypothesis.class_id if d.results else 'car'
        o.classification = [ObjectClassification(label=getattr(ObjectClassification, kind.upper(), 0), probability=1.0)]
        o.shape.type, o.shape.dimensions = Shape.BOUNDING_BOX, d.bbox.size
        k = o.kinematics
        k.pose_with_covariance.pose = d.bbox.center
        k.orientation_availability = DetectedObjectKinematics.AVAILABLE
        if before is not None and 0.02 < now[0] - before[0] < 0.5:      # Detection3D has no speed: from the way since then
            dt = now[0] - before[0]
            v = R.T @ (now[1] - before[1]) / dt
            twist = k.twist_with_covariance.twist
            twist.linear.x, twist.linear.y = float(v[0]), float(v[1])
            twist.angular.z = math.remainder(now[2] - before[2], 2 * math.pi) / dt
            k.has_twist = True
        return o


def main():
    rclpy.init()
    try:
        rclpy.spin(AutowarePerception())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():           # publishing while the launch shuts down is no error
            raise


if __name__ == '__main__':
    main()
