"""그리퍼를 3D 좌표로 보내기 (Gazebo 패키지의 urdf_kin.ArmIK 수치 IK 재사용).

좌표: 로봇 차체 기준 (base_footprint), x 앞, y 왼쪽, z 위, 단위 mm. 그리퍼 끝(두 손가락 끝 사이) 위치.
- POST /arm/goto {x, y, z}            : IK → 도달 가능하면 서보 ID1~3 목표각 설정 (실물 서보 각도로 변환)
- POST /arm/check {x, y, z}           : 도달 가능 여부·관절각만 계산
- POST /arm/xy {x, y}                 : 공식 xyInputSmooth 와 비슷한 2D 모드. x = 팔 회전축에서 앞쪽 거리 (140~210 mm),
                                        y = 어깨 축 높이 기준 위아래 (-120~120 mm). 팔 회전(ID1)은 지금 각도 유지.
- GET  /arm/pose                       : 지금 그리퍼 끝 좌표 (mm)
"""
import math

import numpy as np

TOL_M = 0.003  # 3 mm 이내면 도달로 봄


class ArmRoutes:
    def __init__(self, ik, ctl, sign, yaw_axis_x, joint_reader):
        self.ik, self.ctl, self.sign, self.yx = ik, ctl, sign, yaw_axis_x
        self.read_q = joint_reader  # () -> np.array([yaw, shoulder, elbow]) rad (시뮬 실제 관절)
        q0 = {'arm_yaw_joint': 0.0, 'arm_shoulder_joint': 0.0, 'arm_elbow_joint': 0.0}
        self.shoulder_z = float(ik.u.relative(ik.base, 'ARM_MIDDLE', q0)[2])  # 어깨 축 높이 (m)

    def _servo_from_q(self, q):
        return {1: self.sign[1] * math.degrees(q[0]), 2: self.sign[2] * math.degrees(q[1]),
                3: self.sign[3] * math.degrees(q[2])}

    def solve(self, x_mm, y_mm, z_mm):
        tgt = np.array([x_mm, y_mm, z_mm], float) / 1000.0
        q, err = self.ik.solve(tgt, q0=self.read_q())
        reach = err < TOL_M
        deg = self._servo_from_q(q)
        return {'reachable': bool(reach), 'err_mm': round(err * 1000, 1), 'target_mm': [x_mm, y_mm, z_mm],
                'joints_rad': [round(float(v), 3) for v in q], 'servo_deg': {k: round(v, 1) for k, v in deg.items()},
                'q': q}

    def goto(self, x, y, z, apply=True):
        r = self.solve(x, y, z)
        q = r.pop('q')
        if r['reachable'] and apply:
            with self.ctl.lock:
                self.ctl.homing = False
                for sid, v in r['servo_deg'].items():
                    self.ctl.goal[sid] = v  # IK 모드는 수동 범위(±45°) 대신 URDF 관절 한계를 씀
                    self.ctl.speed[sid] = 40.0
        return r

    def pose(self):
        p = self.ik.tool(self.read_q()) * 1000
        return [round(float(v), 1) for v in p]

    def get(self, h):
        if h.path.startswith('/arm/pose'):
            h._json({'tool_mm': self.pose(), 'shoulder_z_mm': round(self.shoulder_z * 1000, 1)})
            return True
        return False

    def post(self, h, b):
        if h.path in ('/arm/goto', '/arm/check') and isinstance(b, dict):
            try:
                x, y, z = float(b['x']), float(b['y']), float(b['z'])
            except (KeyError, TypeError, ValueError):
                h._json({'error': 'x, y, z (mm) 가 필요합니다'}, 400)
                return True
            h._json(self.goto(x, y, z, apply=h.path == '/arm/goto'))
            return True
        if h.path == '/arm/xy' and isinstance(b, dict):
            fx = max(140.0, min(210.0, float(b.get('x', 130))))
            fy = max(-120.0, min(120.0, float(b.get('y', 50))))
            yaw = self.read_q()[0]
            r = fx / 1000.0
            x = (self.yx + r * math.cos(yaw)) * 1000
            y = r * math.sin(yaw) * 1000
            z = (self.shoulder_z + fy / 1000.0) * 1000
            out = self.goto(x, y, z)
            out['xy_input'] = [fx, fy]
            h._json(out)
            return True
        return False
