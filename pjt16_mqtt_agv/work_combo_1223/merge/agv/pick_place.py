# -*- coding: utf-8 -*-
"""집어서 옮기기(pick and place) 모드: 제자리에서 큐브를 찾아 집고, 수거함 자리에 놓는다 (JETANK 실물용, Python 3.6)

순서는 시뮬레이션(jetank-IsaacSim-simulator feature/cube-sorting, sim_sort_mode.py)과 같다.
  둘러보기 -> 큐브 쪽으로 팔(카메라)을 돌려 다시 보기 -> 위로 접근 -> 내려가 집기 -> 집혔는지 확인 -> 들기
  -> 수거함 쪽으로 돌리기 -> 놓기 -> 팔 초기화. 집기에 실패하면 다시 보고 최대 3번 시도한다.
다른 점: 바퀴는 움직이지 않는다. 팔 각도는 실물 사진으로 맞춘 기준(pick_arm.py)을 쓴다.

안전: 서보마다 실제 각도를 읽어 목표에 못 가면 멈춘다. stop() 이면 그 자리에서 팔을 멈춘다.
카메라가 아래를 볼 때 팔을 내리면 부딪히므로(제조사 예제의 cameraPosCheck) 내리기 전에 카메라를 0도로 올린다.
"""
import math
import threading
import time

import pick_arm as A
import pick_vision as V

SIGN = {1: -1.0}          # 실물 서보 1번은 + 가 오른쪽(카메라로 확인). 이 파일 안에서는 왼쪽을 + 로 쓴다
DRIVE = {1: 14.6, 2: 76.0, 3: -69.9, 4: -26.0}   # 주행 자세 (자율주행이 잘 되던 때 읽은 값). 카메라 방향이 서보 1번에 달려 있어 바꾸지 않는다
CARRY = (0.0, 0.0)        # 들고 돌 때 서보 2, 3번: 위팔 수직, 앞팔 수평 (집게가 높음)
CAM_LOOK, CAM_UP = -30.0, 0.0
GRIP_OPEN = 0.0
GAP = ((0.054, 0.0), (0.030, -40.5), (0.0, -69.0))     # 집게 간격(m) -> 서보 4번 각도: 3cm 큐브에 닿을 때와 빈손으로 맞닿을 때 실측, 열림은 화면으로 어림
SQUEEZE = 0.005           # 집게 간격 목표 = 큐브 크기 - 5mm. 끝까지 조이면 서보가 과부하 보호로 힘을 1/5로 줄인다
HELD_PX = 1000             # 들어 올린 뒤 집게 사이에 큐브 색이 이만큼 보여야 잡은 것
SPEED = 110               # 가장 많이 도는 서보의 속도 (1초에 약 23도)
MIN_SPEED = 20            # 0 은 최고 속도라는 뜻이라 쓰면 안 됨
TOL = 6.0                 # 도착으로 보는 각도 오차
SAFE_Z = 0.10             # 팔을 돌려도 되는 높이
HOVER = 0.055             # 큐브 중심보다 이만큼 위에서 접근
SEARCH = (0.0, 50.0, -50.0)
AHEAD = 0.015             # 본 거리보다 이만큼 더 나가서 집는다 (실물에서 집게가 2cm 덜 나감)
REACH = (0.155, 0.213)      # 집는 높이(2cm)까지 내려갈 수 있는 거리
BIN_YAWS = (-50.0, -75.0, -25.0, 25.0, 50.0)    # 수거함을 찾아 볼 방향 (주행 자세 기준, 오른쪽부터)
BIN_REACH = (0.135, 0.235)      # 수거함 가운데까지의 거리
GRIP_UP = 0.018           # 집게 끝의 계산 높이 = 큐브 가운데 + 이만큼 (12-23 옆모습 영상: 계산 2.1cm 일 때 끝이 바닥 바로 위, 면의 아래 모서리를 물었음)
GRIP_FWD = 0.008          # 큐브를 집을 때 AHEAD 보다 이만큼 더 나간다 (같은 영상: 가까운 면에서 1/4 쯤을 물었음)
HELD_GAP = 3.5            # 물체를 물면 그리퍼가 목표 각도에 이만큼(도) 못 미친다 (실물: 물면 6~11, 빈손 1)
DROP_Z = 0.085            # 놓는 높이 (수거함 벽 4cm 위로 큐브 밑면이 지나감)
TRIES = 3


class Stopped(Exception):
    pass


class PickError(Exception):
    pass


class ServoBus(object):
    """SCSCtrl.TTLServo 로 여러 서보를 함께 움직이고 실제 각도를 읽는다"""
    def __init__(self, ttl):
        self.t = ttl
        self.k = float(ttl.servoInputRange) / ttl.servoAngleRange
        self.lk = threading.Lock()

    def read(self, sid):
        for _ in range(4):
            with self.lk:
                raw, res, err = self.t.packetHandler.read2ByteTxRx(self.t.portHandler, sid, self.t.ADDR_SCS_PRESENT_POSITION)
            if res == 0 and 0 <= raw <= 1023:
                return (raw - self.t.servoInit[sid]) / self.k * SIGN.get(sid, 1.0)
            time.sleep(0.02)
        raise PickError("서보 %d번 응답 없음" % sid)

    def move(self, goals, speeds):
        ids = sorted(goals)
        raw = [max(0, min(1023, int(round(self.t.servoInit[i] + self.k * goals[i] * SIGN.get(i, 1.0))))) for i in ids]
        with self.lk:
            self.t.syncCtrl(ids, [int(speeds[i]) for i in ids], raw)

    def info(self, sid):
        """부하(0~1000), 전압, 온도: 기록용"""
        try:
            with self.lk:
                b = [self.t.packetHandler.read1ByteTxRx(self.t.portHandler, sid, a)[0] for a in (60, 61, 62, 63)]
            return "(부하 %d, %.1fV, %d도)" % (((b[0] << 8) | b[1]) & 1023, b[2] / 10.0, b[3])
        except Exception:
            return ""


class Dropped(PickError):
    """옮기는 중에 큐브를 놓침"""


class PickPlace(object):
    grip_goal = -45.0         # 마지막으로 닫으려 한 그리퍼 각도

    tell = staticmethod(lambda s: None)      # 진행 기록을 GUI 로 보내는 함수 (Agv 가 지정)

    k = 0                     # 몇 번째 집기 시도인지

    def __init__(self, get_image, stop_wheels, on_done, bus=None, log=print):
        """get_image(): 최신 BGR 화면, stop_wheels(): 바퀴 정지, on_done(ok, 설명): 끝났을 때"""
        self.get_image, self.stop_wheels, self.on_done, self.log = get_image, stop_wheels, on_done, log
        self._bus = bus
        self.drive = dict(DRIVE)
        self.state = ""
        self.busy = False
        self.away = False          # 팔이 주행 자세가 아님 (자동 주행을 막는다)
        self.view = None           # (화면, 시각, 상자들): GUI 표시용
        self._stop = threading.Event()
        self.lk = threading.Lock()
        self.size, self.dx, self.dz, self.aim_only = 0.03, 0.0, 0.0, True
        self.want = None           # 이 색 큐브만 집는다 (None = 가까운 것)

    # ------------------------------------------------------------ 외부 제어
    def start(self, size=0.03, dx=0.0, dz=0.0, aim_only=True):
        self.size = max(0.015, min(0.05, size))
        self.dx, self.dz = max(-0.04, min(0.04, dx)), max(-0.03, min(0.04, dz))
        self.aim_only = bool(aim_only)
        return self._launch(self._mission)

    def home(self):
        return self._launch(self._home_job)

    def stop(self):
        if self.busy:
            self._stop.set()

    def _launch(self, job):
        """반환: 시작 못 하면 사유, 시작했으면 ''"""
        with self.lk:
            if self.busy:
                return "팔이 이미 움직이는 중 (정지 후 다시 누르세요)"
            self.busy = True
            self._stop.clear()
        th = threading.Thread(target=self._run, args=(job,))
        th.daemon = True
        th.start()
        return ""

    def _run(self, job):
        ok, msg = False, ""
        try:
            self.stop_wheels()
            if self._bus is None:
                from SCSCtrl import TTLServo
                self._bus = ServoBus(TTLServo)
            self.away = True
            msg = job()
            ok = True
        except Stopped:
            msg = "정지함 (팔은 그 자리에 멈춤, '팔 초기화' 로 되돌리세요)"
        except Exception as e:
            msg = str(e) if isinstance(e, PickError) else "%s: %s" % (type(e).__name__, e)
            if self.away:
                msg += " ('팔 초기화' 로 되돌리세요)"
        if not ok:
            self._freeze()
        self.state = msg
        self.log("[PICK] %s" % msg)
        self.tell(msg)
        self.view = None
        self.busy = False
        try:
            self.on_done(ok, msg)
        except Exception as e:
            self.log("[PICK] 결과 보고 실패: %s" % e)

    def _freeze(self):
        """지금 각도를 목표로 줘서 그 자리에 멈춘다 (그리퍼는 잡은 힘을 유지)"""
        for i in (1, 2, 3, 5):
            try:
                self._bus.move({i: self._bus.read(i)}, {i: 60})
            except Exception:
                pass

    # ------------------------------------------------------------ 팔 동작
    def _say(self, s):
        self.state = s
        self.log("[PICK] %s" % s)
        self.tell(s)

    def _check(self):
        if self._stop.is_set():
            raise Stopped()

    def _sleep(self, sec):
        t = time.time() + sec
        while time.time() < t:
            self._check()
            time.sleep(0.02)

    def _go(self, goals, speed=SPEED, strict=True):
        """서보들이 같은 시간에 도착하게 움직이고 기다린다"""
        self._check()
        now = {i: self._bus.read(i) for i in goals}
        d = {i: abs(goals[i] - now[i]) for i in goals}
        far = max(d.values())
        if far < 0.7:
            return now
        self._bus.move(goals, {i: max(MIN_SPEED, speed * d[i] / far) for i in goals})
        need = far * self._bus.k / speed
        t0 = time.time()
        while True:
            self._sleep(0.06)
            now = {i: self._bus.read(i) for i in goals}
            err = {i: abs(goals[i] - now[i]) for i in goals}
            el = time.time() - t0
            if max(err.values()) < 1.5 or (el > need + 0.4 and max(err.values()) < TOL):
                return now
            if el > need * 1.6 + 1.5:
                if not strict:
                    return now
                i = max(err, key=err.get)
                raise PickError("서보 %d번이 목표까지 못 감 (목표 %.0f도, 지금 %.0f도)" % (i, goals[i], now[i]))

    def _tip(self):
        s = [self._bus.read(i) for i in (1, 2, 3)]
        x, y, z = A.fk(*s)
        return s[0], math.hypot(x, y), z

    def _line(self, r, z, speed=SPEED):
        """지금 팔 방향 그대로, 집게 끝을 (거리, 높이)까지 직선으로"""
        _, r0, z0 = self._tip()
        n = max(1, int(math.ceil(math.hypot(r - r0, z - z0) / 0.02)))
        way = []
        for i in range(1, n + 1):
            q = A.ik_rz(r0 + (r - r0) * i / n, z0 + (z - z0) * i / n)
            if q is None and i < n:
                continue
            if q is None:
                raise PickError("팔이 닿지 않는 자리 (축에서 %.1fcm, 높이 %.1fcm)" % (r * 100, z * 100))
            way.append(q)
        for q in way:
            self._go({2: q[0], 3: q[1]}, speed)

    def _yaw(self, yaw):
        """팔을 yaw 로 돌리고, 덜 간 만큼 한 번 더 보낸다 (집게가 큐브 가운데에 오게)"""
        self._go({1: yaw})
        self._sleep(0.3)
        e = yaw - self._bus.read(1)
        if 1.0 < abs(e) < 8.0:
            self._bus.move({1: max(-A.YAW_MAX, min(A.YAW_MAX, yaw + e))}, {1: 40})
            self._sleep(0.4)

    def _raise(self):
        """낮게 있으면 먼저 똑바로 위로"""
        _, r, z = self._tip()
        if z < SAFE_Z - 0.01:
            self._line(min(max(r, 0.15), 0.215), SAFE_Z + 0.01)

    def _to_carry(self):
        self._raise()
        self._go({2: CARRY[0], 3: CARRY[1]})

    def _home_job(self):
        self._say("팔 초기화 중")
        self._to_carry()
        self._go({1: self.drive[1]})
        self._go({2: self.drive[2], 3: self.drive[3]})
        self._go({4: self.drive[4]}, 150, strict=False)
        self._go({5: CAM_LOOK}, strict=False)
        self.away = False
        return "팔 초기화 완료"

    # ------------------------------------------------------------ 보기
    def _look(self, kind, color=None, near=None, n=6, near_m=0.06, strict=False, bad=None):
        """새 화면 n장을 보고 절반 이상에서 찾은 물체의 중앙값 위치. 못 찾으면 None"""
        import numpy as np
        self._sleep(0.45)            # 흔들림이 가라앉고 새 화면이 올 때까지
        yaw = math.radians(self._bus.read(1))
        last, seen, got, t0 = self.get_image(), {}, 0, time.time()
        while got < n:
            if self._check():
                t0 = time.time()
            if time.time() - t0 > 3.0:
                if got == 0:
                    raise PickError("카메라 화면이 안 들어옴")
                break
            img = self.get_image()
            if img is None or img is last:
                time.sleep(0.01)
                continue
            last, got = img, got + 1
            objs = V.find(np.ascontiguousarray(img), self.size, yaw, kind=kind, near=0.0 if strict else V.NEAR)
            self.view = (img, time.time(), [list(o["box"]) + [o["color"], round(o["r"] * 100, 1), int(o["ok"])] for o in objs
                                            if o["ok"] or o["area"] > 120])
            for o in objs:
                if o["ok"] and (color is None or o["color"] in color):       # color: 색 하나 또는 여러 색
                    if bad is not None and bad(o["x"], o["y"]):      # 물체가 아닌 자리 (매트의 색 칸)
                        continue
                    if near is not None and math.hypot(o["x"] - near[0], o["y"] - near[1]) > near_m:
                        continue
                    seen.setdefault(o["color"], {}).setdefault(got, (o["x"], o["y"]))
        best = None
        for c, f in seen.items():
            if len(f) * 2 < got or len(f) < 2:
                continue
            p = np.median(np.array(list(f.values())), 0)
            r = math.hypot(p[0], p[1])
            if best is None or r < best[3]:
                best = (c, float(p[0]), float(p[1]), r)
        return best

    def _find(self, kind, yaws, color=None):
        for y in yaws:
            self._go({1: max(-A.YAW_MAX, min(A.YAW_MAX, self.drive[1] + y))})
            o = self._look(kind, color)
            if o:
                return o
        return None

    # ------------------------------------------------------------ 임무
    def _mission(self):
        got = self._pick(SEARCH)
        if isinstance(got, str):
            return got
        return self._place(*got)

    def _need_move(self, o):
        """차체를 앞으로 옮겨야 할 거리(m). 제자리 모드에서는 항상 0"""
        return 0.0

    def _nudge(self, d):
        pass

    def _aim_cube(self, yaws):
        """큐브를 찾아 카메라를 그쪽으로 돌려 다시 잰다. 못 찾으면 None"""
        o = self._find("cube", yaws, self.want)
        for _ in range(2):
            if o is None:
                return None
            self._go({1: max(-A.YAW_MAX, min(A.YAW_MAX, math.degrees(math.atan2(o[2], o[1]))))})
            o = self._look("cube", o[0], (o[1], o[2]))
        return o

    def _pick(self, yaws):
        """집어서 들고 있기까지. 반환: (색, 팔 각도, 거리, 높이), 조준만이면 설명 문자열"""
        self._say("팔 준비 중")
        self._to_carry()
        self._go({4: GRIP_OPEN}, 150, strict=False)
        for k in range(TRIES):
            self.k = k
            self._go({5: CAM_LOOK}, strict=False)
            self._say("큐브 찾는 중" + (" (%d번째 시도)" % (k + 1) if k else ""))
            for _ in range(8):
                o = self._aim_cube(yaws)
                d = 0.0 if o is None else self._need_move(o)
                if not d:
                    break
                self._nudge(d)
            if o is None:
                if k + 1 < TRIES:
                    self._lost()
                    continue
                self._home_job()
                raise PickError("큐브를 못 찾음 (흰 바닥 위, 팔 축에서 14~19cm 에 놓아 주세요)")
            color, yaw = o[0], math.degrees(math.atan2(o[2], o[1]))
            if abs(yaw) > A.YAW_MAX:
                self._home_job()
                raise PickError("큐브가 너무 옆에 있음 (%.0f도, 조금 앞으로 옮겨 주세요)" % yaw)
            r = o[3] + AHEAD + GRIP_FWD + self.dx
            if not REACH[0] <= r <= REACH[1]:
                self._home_job()
                raise PickError("%s 큐브가 팔이 닿는 거리 밖 (축에서 %.1fcm, 14~19cm 에 놓아 주세요)" % (KO.get(color, color), o[3] * 100))
            z = max(0.012, self.size / 2.0) + GRIP_UP + self.dz       # 큐브 면의 가운데를 잡는 높이
            self._say("%s 큐브 발견 (%.1fcm, %+.0f도), 위로 접근" % (KO.get(color, color), o[3] * 100, yaw))
            self._go({5: CAM_UP})
            self._yaw(yaw)
            self._line(min(r, 0.19), SAFE_Z + 0.03)
            self._line(r, max(z + HOVER, 0.07))
            if self.aim_only:
                return "조준 완료: 집게가 큐브 바로 위에 있는지 봐 주세요 (끝나면 '팔 초기화')"
            self._say("내려가서 집는 중")
            z = max(0.014, z - 0.002 * k)               # 다시 집을 때는 조금 더 깊이
            while z < 0.02 and A.ik_rz(r, z) is None:       # 먼 자리는 낮게 못 내려가므로 닿는 만큼만
                z += 0.002
            self._line(r, z, 70)
            t = self._tip()
            self.log("[PICK] 집기 직전 집게 끝: 목표 %.1fcm 높이 %.1fcm %+.0f도, 실제 %.1fcm 높이 %.1fcm %+.1f도" % (
                r * 100, z * 100, yaw, t[1] * 100, t[2] * 100, t[0]))
            if abs(getattr(self, "face", None) or 0.0) > 6.0:      # 조금 돌아간 큐브: 살짝 물어 똑바로 세운 뒤 벌렸다가 다시 잡는다
                self._bus.move({4: self.gap_angle(self.size + 0.002)}, {4: 100})
                self._sleep(0.9)
                self._go({4: GRIP_OPEN}, 150, strict=False)
            self._grip(0.003 * k)                       # 다시 집을 때는 3mm 씩 더 좁게
            self._line(r, 0.05, 50)                     # 처음에는 천천히 든다
            self._raise()
            self._line(min(max(r, 0.165), 0.19), SAFE_Z + 0.03)
            if not self._see_held(color):
                self._say("못 집음, 다시 봄")
                self._go({4: GRIP_OPEN}, 150, strict=False)
                self._to_carry()
                continue
            self._to_carry()
            self._go({5: CAM_LOOK}, strict=False)       # 큐브가 그 자리에 남아 있으면 못 집은 것
            if self._look("cube", color, (o[1], o[2])) is not None:
                self._say("큐브가 그 자리에 있음, 다시 집기")
                self._go({4: GRIP_OPEN}, 150, strict=False)
                continue
            self.tell("%s 큐브를 집었음" % KO.get(color, color))
            return color, yaw, r, z
        self._home_job()
        raise PickError("%d번 시도했지만 못 집음" % TRIES)

    def _lost(self):
        """큐브가 안 보일 때, 다시 찾기 전에 할 일 (제자리 집기는 없음)"""

    @staticmethod
    def gap_angle(gap):
        """집게 간격(m) -> 서보 4번 각도"""
        gap = max(0.0, min(GAP[0][0], gap))
        for (g1, a1), (g0, a0) in zip(GAP, GAP[1:]):
            if gap >= g0:
                return a0 + (a1 - a0) * (gap - g0) / (g1 - g0)

    def _grip(self, more=0.0):
        """집게 간격을 (큐브 크기 - 5mm - more)까지만 좁힌다. 집혔는지는 들어 올린 뒤 카메라로 본다"""
        gap = self.size - SQUEEZE - more
        goal = self.grip_goal = self.gap_angle(gap)
        self._bus.move({4: goal}, {4: 100})
        last, still, t0 = self._bus.read(4), 0, time.time()
        while still < 4 and time.time() - t0 < 4.0:
            self._sleep(0.15)
            a = self._bus.read(4)
            still = still + 1 if time.time() - t0 > 0.6 and abs(a - last) < 1.0 else 0
            last = a
        self.log("[PICK] 집게 간격 목표 %.1fcm(%.0f도), 실제 %.0f도 %s" % (gap * 100, goal, last, self._bus.info(4)))

    def _see_held(self, color):
        """큐브를 물고 있는지: 그리퍼가 덜 닫혔고 집게 사이에 큐브 색이 보임 (카메라 0도, 집게 높이 13cm 에서)"""
        a, t0 = None, time.time()
        while time.time() - t0 < 2.5:                # 팔이 다 올라가 멈출 때까지 (올라가는 중에 재면 큐브가 아직 화면 아래에 있음)
            self._sleep(0.3)
            b = [self._bus.read(i) for i in (2, 3)]
            if a is not None and max(abs(p - q) for p, q in zip(a, b)) < 0.5:
                break
            a = b
        self._sleep(0.3)
        last, n, t0 = None, [], time.time()
        while len(n) < 3 and time.time() - t0 < 3.0:
            if self._check():
                t0 = time.time()
            img = self.get_image()
            if img is None or img is last:
                time.sleep(0.01)
                continue
            last = img
            n.append(V.held_pixels(img, color))
        if not n:
            raise PickError("카메라 화면이 안 들어옴")
        self.log("[PICK] 집게 사이 큐브 화소 %s, 그리퍼 %.0f도 %s" % (n, self._bus.read(4), self._bus.info(4)))
        px, open_ = sorted(n)[len(n) // 2], self._bus.read(4) - self.grip_goal
        return px >= HELD_PX and open_ > 1.5 or px >= 250 and open_ > HELD_GAP

    def _find_bin(self, color):
        """수거함을 찾아 그쪽으로 돌려 가운데 놓고 다시 잰다. 반환: (팔 각도, 거리) 또는 None"""
        b = self._find("bin", BIN_YAWS, color)
        for _ in range(2):
            if b is None:
                return None
            yaw = math.degrees(math.atan2(b[2], b[1]))
            self._go({1: max(-A.YAW_MAX, min(A.YAW_MAX, yaw))})
            n = self._look("bin", color, (b[1], b[2]))
            if n is None:
                break
            b = n
        return math.degrees(math.atan2(b[2], b[1])), b[3]

    def _put_back(self, yaw, r, z):
        """큐브를 집었던 자리에 도로 내려놓는다"""
        self._go({5: CAM_UP})
        self._go({1: yaw})
        self._line(min(r, 0.19), SAFE_Z + 0.03)
        self._line(r, z + 0.005, 70)
        self._go({4: GRIP_OPEN}, 150, strict=False)
        self._home_job()
        return ". 큐브는 제자리에 내려놓음"

    def _place(self, color, pick_yaw, pick_r, pick_z):
        name = KO.get(color, color)
        self._say("%s 수거함 찾는 중" % name)
        b = self._find_bin(color)
        why = ""
        if b is None:
            why = "%s 수거함을 못 찾음 (JETANK 오른쪽 앞, 팔 축에서 20cm 에 놓아 주세요)" % name
        elif not BIN_REACH[0] <= b[1] <= BIN_REACH[1]:
            why = "%s 수거함이 %s (팔 축에서 %.1fcm, 14~23cm 에 놓아 주세요)" % (name, "너무 멂" if b[1] > 0.2 else "너무 가까움", b[1] * 100)
        elif abs(b[0]) > A.YAW_MAX:
            why = "%s 수거함이 너무 옆에 있음 (%.0f도, 앞쪽으로 옮겨 주세요)" % (name, b[0])
        if why:
            self._say(why)
            raise PickError(why + self._put_back(pick_yaw, pick_r, pick_z))
        yaw, r = b[0], b[1] + AHEAD
        self._say("%s 수거함 발견 (%.1fcm, %+.0f도), 놓으러 감" % (name, b[1] * 100, yaw))
        self._go({5: CAM_UP})
        self._go({1: yaw})
        self._line(min(max(r, 0.165), 0.19), SAFE_Z + 0.03)
        if not self._see_held(color):
            self._go({4: GRIP_OPEN}, 150, strict=False)
            self._home_job()
            raise Dropped("옮기는 중에 %s 큐브를 놓침" % name)
        self._line(r, SAFE_Z + 0.03)
        self._line(r, DROP_Z, 80)
        self._say("놓는 중")
        self._go({4: GRIP_OPEN}, 150, strict=False)
        self._sleep(0.4)
        self._to_carry()
        self._go({5: CAM_LOOK}, strict=False)
        w = math.radians(yaw)
        out = self._look("cube", color, (b[1] * math.cos(w), b[1] * math.sin(w)), near_m=0.12)
        self._home_job()
        if out is not None:
            raise PickError("%s 큐브가 수거함 밖에 떨어진 것 같음" % name)
        return "%s 큐브를 수거함에 놓음" % name


KO = {"red": "빨강", "green": "초록", "blue": "파랑"}
