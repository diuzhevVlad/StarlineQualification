#!/usr/bin/env python3
import math
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid, MapMetaData
from std_msgs.msg import Header
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2

def read_xyz(msg: PointCloud2):
    gen = pc2.read_points(msg, field_names=('x','y','z'), skip_nans=True)
    xs, ys, zs = [], [], []
    for p in gen:
        try: x, y, z = p[0], p[1], p[2]        # tuple fast path
        except Exception: x, y, z = p['x'], p['y'], p['z']  # record path
        xs.append(float(x)); ys.append(float(y)); zs.append(float(z))
    if not xs:
        return np.empty((0,3), np.float32)
    return np.column_stack([xs,ys,zs]).astype(np.float32)

class CloudToMap(Node):
    def __init__(self):
        super().__init__('cloud_to_map')
        self.declare_parameter('cloud_topic', '/kiss/local_map')
        self.declare_parameter('resolution', 0.2)
        self.declare_parameter('z_offset', 0.0)                # meters; floor threshold = z_offset
        self.declare_parameter('min_points_per_cell', 2)       # occupancy threshold

        self.cloud_topic = self.get_parameter('cloud_topic').get_parameter_value().string_value
        self.res         = float(self.get_parameter('resolution').value)
        self.z_offset    = float(self.get_parameter('z_offset').value)
        self.min_pts     = int(self.get_parameter('min_points_per_cell').value)

        self.map_pub = self.create_publisher(OccupancyGrid, '/map', 1)
        self.create_subscription(PointCloud2, self.cloud_topic, self.on_cloud, 1)
        self.get_logger().info(f"Listening to {self.cloud_topic}, publishing /map")

    def on_cloud(self, msg: PointCloud2):
        pts = read_xyz(msg)
        if pts.shape[0] == 0:
            return

        # ----- floor shift: keep "blue" points with z < z_offset -----
        blue = pts[(pts[:,2] < self.z_offset)]
        if blue.shape[0] == 0:
            return

        res = self.res
        xmin, ymin = pts[:,0].min(), pts[:,1].min()
        xmax, ymax = pts[:,0].max(), pts[:,1].max()

        # snap origin to grid so map aligns with points
        ox = math.floor(xmin / res) * res
        oy = math.floor(ymin / res) * res
        W  = int(math.ceil((xmax - ox) / res))
        H  = int(math.ceil((ymax - oy) / res))
        if W <= 0 or H <= 0:
            return

        # indices vs snapped origin
        gx = np.floor((blue[:,0] - ox) / res).astype(np.int32)
        gy = np.floor((blue[:,1] - oy) / res).astype(np.int32)
        gx = np.clip(gx, 0, W-1); gy = np.clip(gy, 0, H-1)

        # ----- fill a cell only if it has >= min_points_per_cell -----
        lin = (gy * W + gx)
        counts = np.bincount(lin, minlength=H*W).reshape(H, W)
        grid = np.where(counts >= self.min_pts, 100, 0).astype(np.int8)  # 0=free, 100=occupied

        # publish OccupancyGrid
        meta = MapMetaData()
        meta.resolution = res
        meta.width = W
        meta.height = H
        meta.origin.position.x = float(ox)
        meta.origin.position.y = float(oy)
        meta.origin.position.z = 0.3
        meta.origin.orientation.w = 1.0

        out = OccupancyGrid()
        out.header = Header()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = msg.header.frame_id  # align frames
        out.info = meta
        out.data = grid.ravel(order='C').tolist()

        self.map_pub.publish(out)

def main():
    rclpy.init()
    node = CloudToMap()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
