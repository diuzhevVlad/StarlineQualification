#!/usr/bin/env python3
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from sensor_msgs_py import point_cloud2 as pc2

import rerun as rr  # pip install rerun-sdk
from sklearn.cluster import DBSCAN
from geometry_msgs.msg import PoseArray, Pose


def odom_to_T(pose) -> np.ndarray:
    p = pose.position
    q = pose.orientation
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w)],
        [2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)]
    ], dtype=np.float64)
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = [p.x, p.y, p.z]
    return T


def transform_xyz(T: np.ndarray, xyz: np.ndarray) -> np.ndarray:
    if xyz.size == 0:
        return xyz
    ones = np.ones((xyz.shape[0], 1), dtype=np.float64)
    homo = np.hstack([xyz.astype(np.float64), ones])
    out = (T @ homo.T).T
    return out[:, :3].astype(np.float32)


def read_xyz_intensity(msg: PointCloud2):
    """Robust reader using read_points; tolerates mixed field dtypes."""
    names = [f.name for f in msg.fields]
    has_i = 'intensity' in names

    gen = pc2.read_points(
        msg,
        field_names=('x', 'y', 'z', 'intensity') if has_i else ('x', 'y', 'z'),
        skip_nans=True,
    )

    xs, ys, zs = [], [], []
    intens = [] if has_i else None

    for p in gen:
        try:
            # Fast path: tuple/list
            if has_i:
                x, y, z, i = p
                intens.append(float(i))
            else:
                x, y, z = p
        except Exception:
            # Structured record (numpy.void) path
            x = p['x']; y = p['y']; z = p['z']
            if has_i:
                intens.append(float(p['intensity']))
        xs.append(float(x)); ys.append(float(y)); zs.append(float(z))

    if not xs:
        return np.empty((0, 3), np.float32), (np.empty((0,), np.float32) if has_i else None)

    xyz = np.column_stack([
        np.asarray(xs, dtype=np.float32),
        np.asarray(ys, dtype=np.float32),
        np.asarray(zs, dtype=np.float32),
    ])
    if has_i:
        return xyz, np.asarray(intens, dtype=np.float32)
    else:
        return xyz, None


def stamp_to_secs(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class CloudToRerunLidarOdom(Node):
    def __init__(self):
        super().__init__('cloud_to_rerun_lidar_odom')

        # params
        self.declare_parameter('cloud_topic', '/livox/lidar')
        self.declare_parameter('odom_topic', '/kiss/odometry')
        self.declare_parameter('rr_stream', 'lidar_odom/points')
        self.declare_parameter('assume_base_frame', True)  # cloud already in base_link?

        self.cloud_topic = self.get_parameter('cloud_topic').get_parameter_value().string_value
        self.odom_topic  = self.get_parameter('odom_topic').get_parameter_value().string_value
        self.rr_stream   = self.get_parameter('rr_stream').get_parameter_value().string_value
        self.assume_base = bool(self.get_parameter('assume_base_frame').value)

        # if cloud is in a sensor frame, set this extrinsic (base <- sensor)
        self.BASE_T_SENSOR = np.eye(4, dtype=np.float64)

        self.latest_T_wb = None  # lidar_odom(world) <- base_link

        self.create_subscription(Odometry,    self.odom_topic,  self.on_odom,  20)
        self.create_subscription(PointCloud2, self.cloud_topic, self.on_cloud, 10)

        # rr.init("cloud_in_lidar_odom", spawn=True)
        self.pts_window = []
        self.int_window = []
        self.pose_pub = self.create_publisher(PoseArray, '/detected_markers', 1)

        self.saved_markers = []


    def on_odom(self, msg: Odometry):
        self.latest_T_wb = odom_to_T(msg.pose.pose)

    def on_cloud(self, msg: PointCloud2):
        if self.latest_T_wb is None:
            return

        xyz, intensity = read_xyz_intensity(msg)
        if xyz.size == 0:
            return

        # transform into lidar_odom
        world_T_sensor = self.latest_T_wb if self.assume_base else (self.latest_T_wb @ self.BASE_T_SENSOR)
        xyz_world = transform_xyz(world_T_sensor, xyz)
        self.pts_window.append(xyz_world.copy())
        self.int_window.append(intensity.copy())
        if len(self.pts_window) >= 10:
            self.pts_window.pop(0)
            self.int_window.pop(0)
        merged_pts = np.vstack(self.pts_window)
        merged_int = np.concatenate(self.int_window)

        # optional grayscale by intensity
        colors = None
        if merged_int is not None and merged_int.size:
            i_min, i_max = float(merged_int.min()), float(merged_int.max())
            g = (merged_int - i_min) / max(i_max - i_min, 1e-9)
            colors = (np.stack([g, g, g], axis=1) * 255.0).astype(np.uint8)

        mask = (merged_int > 100) & ((merged_pts[:,0] - self.latest_T_wb[0,3])**2+(merged_pts[:,1] - self.latest_T_wb[1,3])**2+(merged_pts[:,2] - self.latest_T_wb[2,3])**2 < 2)
        P = merged_pts[mask]

        # rr.set_time_seconds("ros_time", stamp_to_secs(msg.header.stamp))
        # rr.log(self.rr_stream, rr.Points3D(merged_pts, colors=colors, labels=[f"{i}" for i in merged_int]))
        if len(P) == 0:
            return
        labels = DBSCAN(eps=0.04, min_samples=50).fit(P).labels_
        for k in np.unique(labels):
            if k == -1:
                continue
            pts = P[labels == k]
            if pts.size == 0:
                continue
            center = pts.mean(axis=0)

            to_del = None
            for j in range(len(self.saved_markers)):
                if np.linalg.norm(self.saved_markers[j] - center) < 0.5:
                    to_del = j
                    break
            if to_del is not None:
                self.saved_markers.pop(to_del)
            self.saved_markers.append(center)

        # publish as PoseArray in lidar_odom
        if self.saved_markers:
            pa = PoseArray()
            pa.header.frame_id = 'odom_lidar'
            pa.header.stamp = msg.header.stamp
            for c in self.saved_markers:
                pose = Pose()
                pose.position.x, pose.position.y, pose.position.z = float(c[0]), float(c[1]), float(c[2])
                pose.orientation.w = 1.0  # orientation not defined; identity is fine
                pa.poses.append(pose)
            self.pose_pub.publish(pa)

        # send each cluster with a distinct color
        # palette = np.array([[239,83,80],[102,187,106],[66,165,245],[255,167,38],[171,71,188],[38,166,154],[255,112,67]], dtype=np.uint8)
        # for k in np.unique(labels):
        #     if k == -1:  # noise
        #         continue
        #     pts = P[labels == k]
            # rr.log(f"{self.rr_stream}/cluster_{int(k)}",
            #     rr.Points3D(pts, colors=np.tile(palette[int(k) % len(palette)], (pts.shape[0], 1))))
            
        
        # if colors is None:
        #     rr.log(self.rr_stream, rr.Points3D(merged_pts))
        # else:
        #     rr.log(self.rr_stream, rr.Points3D(merged_pts[mask], colors=colors[mask], labels=[f"{i}" for i in merged_int[mask]]))


def main():
    rclpy.init()
    node = CloudToRerunLidarOdom()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
