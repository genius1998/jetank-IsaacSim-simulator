#!/usr/bin/env python3
"""arm_goto: 그리퍼 끝점 목표 위치(base_footprint 기준, m) -> 역기구학 -> 서보 3개(arm_yaw/shoulder/elbow).

토픽
  /arm_goto           geometry_msgs/Point   목표점 (base_footprint 좌표)
  /arm_goto/joints    std_msgs/Float64MultiArray  [yaw, shoulder, elbow] 직접 지정 (rad)
  /arm_goto/gripper   std_msgs/Float64      0.0 = 닫힘 ... 1.0 = 완전히 열림
  /arm_goto/done      std_msgs/Bool         목표 도달 시 True (한 번)
  /arm_goto/tool      geometry_msgs/PointStamped  현재 끝점 (joint_states 로 계산)

예)  ros2 topic pub --once /arm_goto geometry_msgs/msg/Point "{x: 0.22, y: 0.0, z: 0.08}"
"""
import os

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, PointStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, Float64MultiArray

from jetank_gazebo.urdf_kin import ArmIK, Urdf

SERVO_TOPIC = {'arm_yaw_joint': 'arm_yaw', 'arm_shoulder_joint': 'arm_shoulder', 'arm_elbow_joint': 'arm_elbow'}
GRIPPER_OPEN = 0.785  # rad (gripper_joint 상한)


class ArmGoto(Node):
    def __init__(self):
        super().__init__('arm_goto')
        p = lambda n, v: self.declare_parameter(n, v).value
        urdf_path = p('urdf_path', '') or os.path.join(get_package_share_directory('jetank_gazebo'), 'urdf', 'jetank_gazebo.urdf')
        self.speed = float(p('joint_speed', 0.7))      # rad/s (보간 속도)
        self.rate = float(p('rate', 50.0))
        self.tol = float(p('reach_tolerance', 0.06))    # rad (실제 관절이 따라왔는지)
        self.settle = float(p('settle_timeout', 2.5))   # s
        self.ik = ArmIK(Urdf(open(urdf_path, encoding='utf-8').read()))
        self.cmd = None        # 현재 보내는 관절값
        self.goal = None
        self.actual = {}
        self.reached_at = None
        self.pubs = {j: self.create_publisher(Float64, f'/jetank/servo/{t}', 10) for j, t in SERVO_TOPIC.items()}
        self.grip_pub = self.create_publisher(Float64, '/jetank/servo/gripper', 10)
        self.done_pub = self.create_publisher(Bool, '/arm_goto/done', 10)
        self.tool_pub = self.create_publisher(PointStamped, '/arm_goto/tool', 10)
        self.create_subscription(Point, '/arm_goto', self.on_point, 10)
        self.create_subscription(Float64MultiArray, '/arm_goto/joints', self.on_joints, 10)
        self.create_subscription(Float64, '/arm_goto/gripper', self.on_gripper, 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.create_timer(1.0 / self.rate, self.tick)
        self.get_logger().info(f'arm_goto ready (tool offset in GRIPPER_BASE = {np.round(self.ik.tool_offset, 4).tolist()})')

    # ---------- 입력 ----------
    def on_js(self, msg):
        for n, q in zip(msg.name, msg.position):
            self.actual[n] = q
        if self.cmd is None and all(j in self.actual for j in ArmIK.JOINTS):
            self.cmd = np.array([self.actual[j] for j in ArmIK.JOINTS])
        if all(j in self.actual for j in ArmIK.JOINTS):
            t = self.ik.tool(np.array([self.actual[j] for j in ArmIK.JOINTS]))
            m = PointStamped()
            m.header.stamp = msg.header.stamp
            m.header.frame_id = 'base_footprint'
            m.point.x, m.point.y, m.point.z = map(float, t)
            self.tool_pub.publish(m)

    def on_point(self, msg):
        target = np.array([msg.x, msg.y, msg.z])
        seed = self.goal if self.goal is not None else self.cmd
        q, err = self.ik.solve(target, q0=seed)
        if err > 0.01:
            self.get_logger().warn(f'IK: 목표 {target.round(3).tolist()} 에 {err * 1000:.0f} mm 못 미침 (작업 공간 밖). 가장 가까운 자세로 이동')
        else:
            self.get_logger().info(f'IK: {target.round(3).tolist()} -> q={np.round(q, 3).tolist()} (err {err * 1000:.1f} mm)')
        self.set_goal(q)

    def on_joints(self, msg):
        if len(msg.data) != 3:
            self.get_logger().error('/arm_goto/joints 는 [yaw, shoulder, elbow] 3개')
            return
        lim = self.ik.limits()
        self.set_goal(np.clip(np.array(msg.data, float), lim[:, 0], lim[:, 1]))

    def on_gripper(self, msg):
        v = min(max(float(msg.data), 0.0), 1.0)
        self.grip_pub.publish(Float64(data=v * GRIPPER_OPEN))

    def set_goal(self, q):
        self.goal = np.asarray(q, float)
        self.reached_at = None
        if self.cmd is None:
            self.cmd = self.goal.copy()

    # ---------- 보간 + 도달 판정 ----------
    def tick(self):
        if self.goal is None or self.cmd is None:
            return
        step = self.speed / self.rate
        d = self.goal - self.cmd
        n = np.max(np.abs(d))
        self.cmd = self.goal.copy() if n <= step else self.cmd + d * (step / n)
        for j, v in zip(ArmIK.JOINTS, self.cmd):
            self.pubs[j].publish(Float64(data=float(v)))
        if n > step:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.reached_at is None:
            self.reached_at = now
        act = [self.actual.get(j) for j in ArmIK.JOINTS]
        close = all(a is not None for a in act) and np.max(np.abs(np.array(act) - self.goal)) < self.tol
        if close or now - self.reached_at > self.settle:
            if not close:
                self.get_logger().warn('관절이 목표까지 완전히 따라오지 않았지만 진행합니다')
            self.done_pub.publish(Bool(data=True))
            self.goal = None  # 마지막 cmd 는 계속 유지되도록 tick 에서 재전송하지 않아도 컨트롤러가 유지


def main():
    rclpy.init()
    n = ArmGoto()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
