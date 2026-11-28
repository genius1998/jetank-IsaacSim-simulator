#!/usr/bin/env python3
"""Gazebo 광각 핀홀 카메라(/jetank/camera/wide, rgb8 800x600)를
실제 JETANK(JetBot Camera) 와 같은 224x224 bgr8 160도 어안 이미지(/jetank/camera/image_raw)로 변환."""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from jetank_gazebo.fisheye import build_map, apply_map


class FisheyeNode(Node):
    def __init__(self):
        super().__init__('fisheye_node')
        self.out_w = self.declare_parameter('width', 224).value
        self.out_h = self.declare_parameter('height', 224).value
        self.fov = self.declare_parameter('diag_fov_deg', 160.0).value
        self.maps = None
        self.key = None
        self.pub = self.create_publisher(Image, '/jetank/camera/image_raw', qos_profile_sensor_data)
        self.create_subscription(Image, '/jetank/camera/wide', self.cb, qos_profile_sensor_data)
        self.get_logger().info('fisheye: /jetank/camera/wide -> /jetank/camera/image_raw')

    def cb(self, msg: Image):
        ch = 4 if msg.encoding in ('rgba8', 'bgra8') else 3
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
        img = img.reshape(msg.height, msg.width, ch)[:, :, :3]
        if msg.encoding.startswith('rgb'):
            img = img[:, :, ::-1]  # -> BGR (JetBot Camera.value 와 같은 순서)
        key = (msg.width, msg.height)
        if key != self.key:
            self.maps = build_map(msg.width, msg.height, self.out_w, self.out_h, self.fov)
            self.key = key
        out = np.ascontiguousarray(apply_map(np.ascontiguousarray(img), self.maps))
        o = Image()
        o.header = msg.header
        o.header.frame_id = 'camera_optical_frame'
        o.height, o.width = out.shape[:2]
        o.encoding = 'bgr8'
        o.step = o.width * 3
        o.data = out.tobytes()
        self.pub.publish(o)


def main():
    rclpy.init()
    n = FisheyeNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
