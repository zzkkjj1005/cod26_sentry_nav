#!/usr/bin/env python3
"""Lightweight ROS 2 node that publishes a binary PCL v0.7 XYZ .pcd file on /map_3d_cloud (TRANSIENT_LOCAL)."""
import struct
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


def load_binary_xyz_pcd(path: str) -> np.ndarray:
    with open(path, 'rb') as f:
        header_lines = []
        while True:
            line = f.readline()
            if not line:
                raise ValueError('Unexpected EOF while reading PCD header')
            text = line.decode('ascii', errors='ignore').strip()
            header_lines.append(text)
            if text.startswith('DATA '):
                data_mode = text.split()[1].lower()
                break
        n_points = 0
        for hl in header_lines:
            if hl.startswith('POINTS '):
                n_points = int(hl.split()[1])
        if data_mode == 'binary':
            raw = f.read(n_points * 12)
            pts = np.frombuffer(raw, dtype='<f4').reshape(-1, 3)
            return pts.copy()
        elif data_mode == 'ascii':
            pts = np.loadtxt(f, dtype=np.float32, usecols=(0, 1, 2))
            return np.atleast_2d(pts)
        else:
            raise ValueError(f'Unsupported PCD DATA mode: {data_mode}')


class PcdMapPublisher(Node):
    def __init__(self):
        super().__init__('pcd_map_publisher')
        self.declare_parameter('pcd_path', '/home/kanin/cod26/src/cod_navigation/src/cod_bringup/maps/rmul2027.pcd')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('topic', '/map_3d_cloud')
        self.declare_parameter('republish_sec', 5.0)

        pcd_path = self.get_parameter('pcd_path').get_parameter_value().string_value
        frame_id = self.get_parameter('frame_id').get_parameter_value().string_value
        topic = self.get_parameter('topic').get_parameter_value().string_value
        repub = self.get_parameter('republish_sec').get_parameter_value().double_value

        pts = load_binary_xyz_pcd(pcd_path)
        self.get_logger().info(f'Loaded {len(pts)} 3D map points from {pcd_path}')

        msg = PointCloud2()
        msg.header = Header(frame_id=frame_id)
        msg.height = 1
        msg.width = len(pts)
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * len(pts)
        msg.is_dense = True
        msg.data = np.ascontiguousarray(pts, dtype='<f4').tobytes()
        self.msg = msg

        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.pub = self.create_publisher(PointCloud2, topic, qos)
        self._publish()
        if repub > 0.0:
            self.create_timer(repub, self._publish)

    def _publish(self):
        self.msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.msg)


def main():
    rclpy.init()
    node = PcdMapPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
