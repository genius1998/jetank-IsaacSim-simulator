#!/usr/bin/env python3
"""시작할 때 팔·카메라 서보를 기본 자세로 보낸다 (몇 초 동안 반복 후 종료).
실물 DataCollection 에서는 카메라 서보(5번)를 -30도로 두었다. 시뮬레이션 관절 부호는 실물과 다를 수 있어
camera_tilt 는 rad 값으로 직접 맞춘다 (+ 가 아래쪽)."""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64

JOINTS = ['arm_yaw', 'arm_shoulder', 'arm_elbow', 'gripper', 'camera_tilt']


class ServoPose(Node):
    def __init__(self):
        super().__init__('servo_pose')
        self.vals = {j: float(self.declare_parameter(j, 0.35 if j == 'camera_tilt' else 0.0).value) for j in JOINTS}
        self.repeat = int(self.declare_parameter('repeat', 10).value)
        self.pubs = {j: self.create_publisher(Float64, f'/jetank/servo/{j}', 10) for j in JOINTS}
        self.n = 0
        self.timer = self.create_timer(0.5, self.tick)

    def tick(self):
        for j, p in self.pubs.items():
            p.publish(Float64(data=self.vals[j]))
        self.n += 1
        if self.n >= self.repeat:
            self.get_logger().info(f'servo pose sent: {self.vals}')
            self.timer.cancel()
            raise SystemExit


def main():
    rclpy.init()
    n = ServoPose()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit):
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
