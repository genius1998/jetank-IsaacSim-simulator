#!/usr/bin/env python3
"""기존 Road_Following 모델(best_steering_model_xy_test.pth)로 Gazebo 속 JETANK 를 주행시킨다.
/jetank/camera/image_raw (bgr8 224x224) -> /cmd_vel. 디버그 이미지는 /road_following/debug.
실행 중 게인 변경: ros2 param set /road_following speed_gain 0.25"""
import os

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image

from jetank_gazebo.road_following import CvLineFollower, RoadFollower, motors_to_twist

try:
    import cv2
except ImportError:
    cv2 = None


class RoadFollowingNode(Node):
    def __init__(self):
        super().__init__('road_following')
        p = lambda n, v: self.declare_parameter(n, v).value
        model_path = os.path.expanduser(str(p('model_path', '~/Road_Following/best_steering_model_xy_test.pth')))
        gains = (p('speed_gain', 0.2), p('steering_gain', 0.2), p('steering_dgain', 0.0), p('steering_bias', 0.0),
                 p('device', '') or None)
        if os.path.isfile(model_path):
            self.rf = RoadFollower(model_path, *gains)
        elif p('allow_cv_fallback', True):
            self.get_logger().warn(f'모델 파일이 없습니다: {model_path} -> OpenCV 검은 선 추종으로 대체합니다 '
                                   f'(.pth 를 넣고 model_path:=... 로 다시 실행하면 학습 모델 사용)')
            self.rf = CvLineFollower(*gains)
            model_path = '(opencv fallback)'
        else:
            raise RuntimeError(f'모델 파일이 없습니다: {model_path} (model_path:=... 로 지정)')
        self.max_wheel_speed = p('max_wheel_speed', 0.4)
        self.track_width = p('track_width', 0.12)
        self.enabled = p('enabled', True)
        self.add_on_set_parameters_callback(self.on_params)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.dbg = self.create_publisher(Image, '/road_following/debug', 1)
        self.create_subscription(Image, '/jetank/camera/image_raw', self.cb, qos_profile_sensor_data)
        self.get_logger().info(f'model={model_path} device={self.rf.device}')

    def on_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for prm in params:
            if prm.name in ('speed_gain', 'steering_gain', 'steering_dgain', 'steering_bias'):
                setattr(self.rf, prm.name, float(prm.value))
            elif prm.name in ('max_wheel_speed', 'track_width'):
                setattr(self, prm.name, float(prm.value))
            elif prm.name == 'enabled':
                self.enabled = bool(prm.value)
                if not self.enabled:
                    self.cmd.publish(Twist())
        return SetParametersResult(successful=True)

    def cb(self, msg: Image):
        if msg.encoding != 'bgr8':
            self.get_logger().warn(f'bgr8 이 아님: {msg.encoding}', throttle_duration_sec=5)
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        x, y, left, right = self.rf.step(img)
        if self.enabled:
            v, w = motors_to_twist(left, right, self.max_wheel_speed, self.track_width)
            t = Twist()
            t.linear.x, t.angular.z = v, w
            self.cmd.publish(t)
        if cv2 is not None and self.dbg.get_subscription_count() > 0:
            d = img.copy()
            h, wd = d.shape[:2]
            px, py = int(x * wd / 2 + wd / 2), int(y * h / 2 + h / 2)
            cv2.circle(d, (px, py), 8, (0, 255, 0), 3)
            cv2.line(d, (px, py), (wd // 2, h), (255, 0, 0), 3)
            o = Image(header=msg.header, height=h, width=wd, encoding='bgr8', step=wd * 3, data=d.tobytes())
            self.dbg.publish(o)

    def stop(self):
        self.cmd.publish(Twist())


def main():
    rclpy.init()
    n = RoadFollowingNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.stop()
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
