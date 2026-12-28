#!/usr/bin/env python3
"""The sensors of a car of campus_gyor_gz as the sensing of Autoware, in place of a sensor kit.

  in   /<vehicle>/<lidar>/points             sensor_msgs/PointCloud2 of the lidars switched on (parameter lidars)
       /tf_static                            places of the lidars on the car
       /<vehicle>/gps/nova/current_pose      geometry_msgs/PoseStamped of the GNSS receiver
       /<vehicle>/gps/nova/imu/data_raw      sensor_msgs/Imu
       /<vehicle>/vehicle_status             geometry_msgs/TwistStamped: speed and yaw rate
  out  /sensing/lidar/concatenated/pointcloud  one cloud of all lidars, without the points on the car itself (base_link)
       /sensing/gnss/pose_with_covariance    where the car is about, only used to start the localization; kept back
                                             until the point cloud map is loaded, which it would miss for good otherwise
       /sensing/imu/imu_data

The car moves on while the lidars turn. As the distortion corrector of Autoware does, every point is brought to where
the car was at the time stamp of the cloud, its beginning, with the speed and yaw rate of the car.
"""
import math
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')      # more threads only wait for each other on clouds of this size
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TwistStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2, PointField
from tf2_msgs.msg import TFMessage

from autoware_vehicle import CARS, seconds

# the car itself in its base_link (hub of the rear wheels): rear, front, half of the width, top [m]
BODY = {'lexus3': (-1.15, 3.95, 1.15, 2.2), 'nissan9': (-0.95, 3.80, 1.05, 1.5)}
POINT = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('intensity', 'u1'), ('return_type', 'u1'), ('channel', '<u2')])
FIELDS = [PointField(name=n, offset=o, datatype=t, count=1) for n, o, t in (
    ('x', 0, PointField.FLOAT32), ('y', 4, PointField.FLOAT32), ('z', 8, PointField.FLOAT32),
    ('intensity', 12, PointField.UINT8), ('return_type', 13, PointField.UINT8), ('channel', 14, PointField.UINT16))]
MAP_SERVICE = '/map/get_differential_pointcloud_map'


class AutowareSensing(Node):
    def __init__(self):
        super().__init__('autoware_sensing')
        car = self.declare_parameter('vehicle', 'lexus3').value
        self.lift = CARS[car][2] - self.declare_parameter('base_link_height', 0.0).value       # simulator -> Autoware
        self.body = BODY[car]
        topics = self.declare_parameter('lidars', [f'/{car}/os_center/points']).value
        self.lidars, self.places, self.scans, self.fixes, self.map = len(topics), {}, {}, 0, False
        self.speed = self.yaw_rate = 0.0
        self.cloud = self.create_publisher(PointCloud2, '/sensing/lidar/concatenated/pointcloud', 2)
        self.gnss = self.create_publisher(PoseWithCovarianceStamped, '/sensing/gnss/pose_with_covariance', 1)
        self.imu = self.create_publisher(Imu, '/sensing/imu/imu_data', 10)

        self.create_subscription(TFMessage, '/tf_static', self.on_places,
                                 QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        for topic in topics:
            self.create_subscription(PointCloud2, topic, self.on_scan, 5)     # reliable: of best effort many get lost
        self.create_subscription(PoseStamped, f'/{car}/gps/nova/current_pose', self.on_fix, qos_profile_sensor_data)
        self.create_subscription(Imu, f'/{car}/gps/nova/imu/data_raw', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, f'/{car}/vehicle_status', self.on_status, qos_profile_sensor_data)

    def on_places(self, msg):
        for t in msg.transforms:
            q, p = t.transform.rotation, t.transform.translation
            x, y, z, w = q.x, q.y, q.z, q.w
            turn = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                             [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                             [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]], np.float32)
            self.places[t.child_frame_id] = turn.T, np.array([p.x, p.y, p.z], np.float32)

    def on_scan(self, msg):
        place = self.places.get(msg.header.frame_id)
        if place is None:
            return
        fields = {f.name: f.offset for f in msg.fields}
        points = np.frombuffer(msg.data, np.dtype({'names': ['xyz', 't', 'reflectivity', 'ring', 'range'],
                                                   'formats': ['3<f4', '<u4', '<u2', '<u2', '<u4'], 'itemsize': msg.point_step,
                                                   'offsets': [fields[n] for n in ('x', 't', 'reflectivity', 'ring', 'range')]}))
        points = points[points['range'] > 0]                                  # nothing came back from the others
        x, y, z = (points['xyz'] @ place[0] + place[1]).T
        rear, front, side, top = self.body
        out = (x < rear) | (x > front) | (np.abs(y) > side) | (z > top)
        x, y, z, points = x[out], y[out], z[out], points[out]
        cloud = np.zeros(len(points), POINT)
        later = points['t'] * np.float32(1e-9)
        way, turn = np.float32(self.speed) * later, np.float32(self.yaw_rate) * later
        sin, cos = np.sin(turn), np.cos(turn)
        cloud['x'], cloud['y'], cloud['z'] = way + x * cos - y * sin, way * turn / 2 + x * sin + y * cos, z + self.lift
        cloud['intensity'], cloud['channel'] = points['reflectivity'], points['ring']

        stamp = seconds(msg.header.stamp)
        self.scans = {t: s for t, s in self.scans.items() if abs(stamp - t) < 0.55}
        scan = self.scans.setdefault(stamp, [])
        scan.append(cloud)
        if len(scan) == self.lidars:                                          # all lidars measure at the same moments
            del self.scans[stamp]
            self.send(msg.header.stamp, np.concatenate(scan))

    def send(self, stamp, cloud):
        out = PointCloud2(height=1, width=len(cloud), fields=FIELDS, point_step=POINT.itemsize,
                          row_step=cloud.nbytes, is_dense=True)
        out.header.stamp, out.header.frame_id = stamp, 'base_link'
        out.data.frombytes(cloud.tobytes())
        self.cloud.publish(out)

    def on_status(self, msg):
        self.speed, self.yaw_rate = msg.twist.linear.x, msg.twist.angular.z

    def on_fix(self, msg):
        self.fixes += 1
        if not self.map and self.fixes % 50 == 0:
            self.map = any(name == MAP_SERVICE for name, _ in self.get_service_names_and_types())
        if not self.map or self.fixes % 5:                                    # 10 Hz of 50
            return
        out = PoseWithCovarianceStamped(header=msg.header)
        out.pose.pose = msg.pose
        out.pose.pose.position.z -= self.lift
        out.pose.covariance[0] = out.pose.covariance[7] = out.pose.covariance[14] = 0.01
        out.pose.covariance[21] = out.pose.covariance[28] = out.pose.covariance[35] = math.radians(1) ** 2
        self.gnss.publish(out)

    def on_imu(self, msg):
        msg.header.frame_id = 'base_link'
        for i in (0, 4, 8):
            msg.angular_velocity_covariance[i], msg.linear_acceleration_covariance[i] = 1e-4, 1e-2
        self.imu.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(AutowareSensing())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():           # publishing while the launch shuts down is no error
            raise


if __name__ == '__main__':
    main()
