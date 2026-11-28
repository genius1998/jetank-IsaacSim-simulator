"""URDF 순기구학(FK) + 수치 역기구학(IK). numpy 와 xml 만 사용 (ROS 없이도 동작).

JETANK 팔은 메시 좌표계가 복잡해서 해석적 IK 대신 URDF 를 그대로 읽어 감쇠 최소제곱(DLS)으로 푼다.
"""
import math
import xml.etree.ElementTree as ET

import numpy as np


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _tf(xyz, rpy):
    T = np.eye(4)
    T[:3, :3] = _rpy(*rpy)
    T[:3, 3] = xyz
    return T


def _axis_angle(axis, q):
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    T = np.eye(4)
    T[:3, :3] = np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K
    return T


def _vec(s, default):
    return [float(v) for v in s.split()] if s else default


class Urdf:
    def __init__(self, text):
        root = ET.fromstring(text)
        self.joints = {}
        self.parent_of = {}  # child link -> joint name
        for j in root.findall('joint'):
            o = j.find('origin')
            ax = j.find('axis')
            lim = j.find('limit')
            info = dict(
                name=j.get('name'), type=j.get('type'),
                parent=j.find('parent').get('link'), child=j.find('child').get('link'),
                T=_tf(_vec(o.get('xyz') if o is not None else None, [0, 0, 0]),
                      _vec(o.get('rpy') if o is not None else None, [0, 0, 0])),
                axis=_vec(ax.get('xyz') if ax is not None else None, [1, 0, 0]),
                lower=float(lim.get('lower', '-1e9')) if lim is not None else -1e9,
                upper=float(lim.get('upper', '1e9')) if lim is not None else 1e9,
            )
            self.joints[info['name']] = info
            self.parent_of[info['child']] = info['name']

    def chain(self, link):
        out = []
        while link in self.parent_of:
            j = self.joints[self.parent_of[link]]
            out.append(j)
            link = j['parent']
        return out[::-1], link

    def fk(self, link, q):
        """root 링크 기준 link 의 4x4 변환. q: {joint: rad}"""
        chain, _ = self.chain(link)
        T = np.eye(4)
        for j in chain:
            T = T @ j['T']
            if j['type'] in ('revolute', 'continuous'):
                T = T @ _axis_angle(j['axis'], q.get(j['name'], 0.0))
        return T

    def point(self, link, q, p_local=(0, 0, 0)):
        return (self.fk(link, q) @ np.array([*p_local, 1.0]))[:3]

    def relative(self, frm, link, q, p_local=(0, 0, 0)):
        """frm 링크 좌표계로 본 link 위의 점"""
        Tf = self.fk(frm, q)
        return (np.linalg.inv(Tf) @ np.append(self.point(link, q, p_local), 1.0))[:3]


class ArmIK:
    """arm_yaw / arm_shoulder / arm_elbow 3관절로 그리퍼 끝점(tool point)의 위치를 맞춘다."""

    JOINTS = ('arm_yaw_joint', 'arm_shoulder_joint', 'arm_elbow_joint')

    def __init__(self, urdf: Urdf, base='base_footprint', tool_link='GRIPPER_BASE', tool_offset=None):
        self.u = urdf
        self.base = base
        self.tool_link = tool_link
        self.tool_offset = np.asarray(tool_offset if tool_offset is not None else self.default_tool_offset(), float)

    def default_tool_offset(self):
        """그리퍼를 연 상태에서 두 손가락 끝 링크(L2/R2) 원점의 중간점을 GRIPPER_BASE 좌표로 구한다."""
        q = {}
        a = self.u.relative(self.tool_link, 'GRIPPER_L2', q)
        b = self.u.relative(self.tool_link, 'GRIPPER_R2', q)
        return (a + b) / 2

    def tool(self, qv, extra=None):
        q = dict(zip(self.JOINTS, qv))
        if extra:
            q.update(extra)
        return self.u.relative(self.base, self.tool_link, q, self.tool_offset)

    def limits(self):
        return np.array([[self.u.joints[j]['lower'], self.u.joints[j]['upper']] for j in self.JOINTS])

    def solve(self, target, q0=None, iters=200, tol=1e-4, damping=0.02, extra=None):
        """target (base 좌표, m) -> (관절값 3개, 남은 오차 m). 여러 초기값에서 풀어 가장 좋은 해를 돌려준다."""
        lim = self.limits()
        target = np.asarray(target, float)
        seeds = [np.zeros(3) if q0 is None else np.asarray(q0, float)]
        yaw0 = math.atan2(target[1], target[0])
        for s in (-0.3, 0.3, 0.8):
            for e in (-1.2, -0.4, 0.4):
                seeds.append(np.array([yaw0, s, e]))
        best, best_err = None, 1e9
        for q in seeds:
            q = np.clip(q.copy(), lim[:, 0], lim[:, 1])
            for _ in range(iters):
                p = self.tool(q, extra)
                e = target - p
                if np.linalg.norm(e) < tol:
                    break
                J = np.zeros((3, 3))
                h = 1e-5
                for i in range(3):
                    dq = q.copy()
                    dq[i] += h
                    J[:, i] = (self.tool(dq, extra) - p) / h
                dqv = J.T @ np.linalg.solve(J @ J.T + damping ** 2 * np.eye(3), e)
                n = np.linalg.norm(dqv)
                if n > 0.3:
                    dqv *= 0.3 / n
                q = np.clip(q + dqv, lim[:, 0], lim[:, 1])
            err = float(np.linalg.norm(target - self.tool(q, extra)))
            if err < best_err:
                best, best_err = q, err
            if err < tol:
                break
        return best, best_err
