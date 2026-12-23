# -*- coding: utf-8 -*-
"""집기용 팔 각도 계산 (JETANK 실물용, 순수 계산: 서보를 움직이지 않음)

2026-12-22 실물 옆모습 사진과 서보 값(2번 76도, 3번 -69.9도)으로 맞춘 기준 (work_pick_1222/side_fit.py):
서보 2, 3번이 0도면 위팔은 수직, 앞팔은 앞으로 수평. 서보 2번 + = 위팔이 뒤로 눕음, 서보 3번 + = 앞팔이 위로.
제조사 코드 TTLServo.xyInput 은 2, 3번 방향이 이 로봇과 반대라서 쓰면 안 된다.
좌표: 팔 회전축 기준 x 앞, y 왼쪽, z 바닥에서 높이 (m).
"""
import math

SH_X, SH_Z = 0.0136, 0.1683     # 회전축 -> 어깨축 앞 거리, 어깨축 높이 (도면)
L1, L2 = 0.095, 0.165           # 어깨-팔꿈치(도면), 팔꿈치-집게 끝(사진)
YAW_MAX = 88.0
LIM2, LIM3 = (-105.0, 80.0), (-75.0, 95.0)


def fk(s1, s2, s3):
    """서보 각도(deg) -> (x, y, z)"""
    a = math.radians(90.0 + s2)
    b = math.radians(s2 + s3)
    r = SH_X + L1 * math.cos(a) + L2 * math.cos(b)
    z = SH_Z + L1 * math.sin(a) + L2 * math.sin(b)
    w = math.radians(s1)
    return r * math.cos(w), r * math.sin(w), z


def ik_rz(r, z):
    """(회전축에서 거리, 높이) -> (s2, s3) deg, 닿지 않거나 범위 밖이면 None"""
    x, h = r - SH_X, z - SH_Z
    d2 = x * x + h * h
    c = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if abs(c) > 1:
        return None
    k = -math.acos(c)
    a = math.atan2(h, x) - math.atan2(L2 * math.sin(k), L1 + L2 * math.cos(k))
    s2 = math.degrees(a) - 90.0
    s3 = math.degrees(k) + 90.0
    ok = LIM2[0] <= s2 <= LIM2[1] and LIM3[0] <= s3 <= LIM3[1]
    return (s2, s3) if ok else None
