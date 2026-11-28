#!/usr/bin/env python3
"""pick_place: arm_goto 를 이용해 로봇 앞의 큐브를 집어 옆으로 옮겨 놓는다.

목표점은 팔 회전축 기준 극좌표 (반지름 r, 회전각 yaw, 높이 z) 로 정한 뒤 base_footprint 좌표로 바꿔 /arm_goto 에 보낸다.
JETANK 팔은 elbow 상한(1.0 rad) 때문에 바로 위에서 수직으로 내려가는 자세가 안 나와서,
'조금 바깥쪽 위 -> 안쪽 아래' 로 비스듬히 접근한다 (손가락이 좌우로 벌어져 있어 큐브와 부딪히지 않음).
"""
import math
import time

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from std_msgs.msg import Bool, Float64, Float64MultiArray

YAW_AXIS_X = 0.0445  # base_footprint 에서 arm_yaw 축 위치 (URDF FK 로 확인)


class PickPlace(Node):
    def __init__(self):
        super().__init__('pick_place')
        p = lambda n, v: self.declare_parameter(n, v).value
        self.pick_r = float(p('pick_r', 0.1555))      # 큐브 중심까지 반지름 (x=0.20)
        self.pick_yaw = float(p('pick_yaw', 0.0))
        self.place_yaw = float(p('place_yaw', 1.2))   # 왼쪽 앞 (rad)
        self.grasp_z = float(p('grasp_z', 0.033))     # 손가락 중간점 높이 (3 cm 큐브, 손끝이 바닥에 닿지 않게)
        self.above_dr = float(p('above_dr', 0.025))
        self.above_z = float(p('above_z', 0.085))
        self.carry_z = float(p('carry_z', 0.09))
        self.loops = int(p('loops', 1))
        self.start_delay = float(p('start_delay', 3.0))
        self.goto = self.create_publisher(Point, '/arm_goto', 10)
        self.grip = self.create_publisher(Float64, '/arm_goto/gripper', 10)
        self.joints = self.create_publisher(Float64MultiArray, '/arm_goto/joints', 10)
        self.pause = float(p('pause', 0.6))
        self.status = self.create_publisher(Bool, '/pick_place/finished', 10)
        self.create_subscription(Bool, '/arm_goto/done', self.on_done, 10)
        self.done = False

    def on_done(self, msg):
        self.done = bool(msg.data)

    def polar(self, r, yaw, z):
        return Point(x=YAW_AXIS_X + r * math.cos(yaw), y=r * math.sin(yaw), z=z)

    def move(self, r, yaw, z, label, timeout=12.0):
        self.get_logger().info(f'[{label}] r={r:.3f} yaw={yaw:.2f} z={z:.3f}')
        self.done = False
        self.goto.publish(self.polar(r, yaw, z))
        t0 = time.time()
        while rclpy.ok() and not self.done and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not self.done:
            self.get_logger().warn(f'[{label}] 시간 초과, 다음 단계로')
        self.wait(self.pause)

    def gripper(self, v, wait, label):
        self.get_logger().info(f'[{label}] gripper={v}')
        self.grip.publish(Float64(data=v))
        self.wait(wait)

    def wait(self, sec):
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < sec:
            rclpy.spin_once(self, timeout_sec=0.05)

    def run(self):
        self.wait(self.start_delay)
        for i in range(self.loops):
            a, b = (self.pick_yaw, self.place_yaw) if i % 2 == 0 else (self.place_yaw, self.pick_yaw)
            r = self.pick_r
            self.gripper(1.0, 1.0, '열기')
            self.move(r + self.above_dr, a, self.above_z, '집기 위치 위')
            self.move(r, a, self.grasp_z, '집기 위치로 내려감')
            self.gripper(0.0, 1.5, '잡기')
            self.move(r + self.above_dr, a, self.carry_z, '들어올리기')
            self.move(r + self.above_dr, b, self.carry_z, '옮기기')
            self.move(r, b, self.grasp_z + 0.004, '내려놓기 위치')
            self.gripper(1.0, 1.0, '놓기')
            self.move(r + self.above_dr, b, self.above_z, '빠지기')
        self.get_logger().info('[대기 자세] 관절 0')
        self.done = False
        self.joints.publish(Float64MultiArray(data=[0.0, 0.0, 0.0]))
        t0 = time.time()
        while rclpy.ok() and not self.done and time.time() - t0 < 10.0:
            rclpy.spin_once(self, timeout_sec=0.05)
        self.status.publish(Bool(data=True))
        self.get_logger().info('pick & place 완료')


def main():
    rclpy.init()
    n = PickPlace()
    try:
        n.run()
        n.wait(1.0)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
