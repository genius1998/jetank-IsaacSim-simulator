import io
def ed(fn,reps):
    s=io.open('agv/'+fn,encoding='utf8',newline='').read(); nl='\r\n' if '\r\n' in s else '\n'; s=s.replace('\r\n','\n')
    for a,b in reps:
        assert s.count(a)==1,(fn,s.count(a),a[:70]); s=s.replace(a,b)
    io.open('agv/'+fn,'w',encoding='utf8',newline='').write(s.replace('\n',nl))
ed('auto_drive.py',[
("        self.set_motors, self.stop_motors, self.log = set_motors, stop, log\n",
"""        self.out = (0.0, 0.0)        # 지금 바퀴에 준 출력 (집기 코드가 달린 거리를 셀 때 쓴다)

        def move(left, right):
            self.out = (left, right)
            set_motors(left, right)

        def halt():
            self.out = (0.0, 0.0)
            stop()
        self.set_motors, self.stop_motors, self.log = move, halt, log
"""),
("    def enable(self, speed, gain=STEER_GAIN, cone=False, trim=STEER_TRIM):\n        if not self.enabled or self.paused:   # 새로 출발: 위치와 콘 기억을 처음부터 (주행 중 설정 변경이면 유지)\n",
"    def enable(self, speed, gain=STEER_GAIN, cone=False, trim=STEER_TRIM, keep=False):\n        \"\"\"keep: 집으려고 잠깐 멈췄다가 이어서 달림. 갈림길에서 정한 길을 잊지 않는다\"\"\"\n        if (not self.enabled or self.paused) and not keep:   # 새로 출발: 위치와 콘 기억을 처음부터 (주행 중 설정 변경이면 유지)\n"),
])
ed('diag_route.py',[
("REARM = 8.0 ","MERGED_Y = 0.36                # 사선이 본선에 붙어 나란해진 뒤 (카메라 y). 여기부터는 멈춰서 집어도 된다\nREARM = 8.0 "),
("def _dense(P, n=300):",'''def looks_cone(img, u, v):
    """콘 후보 (u, v = 받침) 둘레가 주황색인지. 빨강 큐브나 수거함을 콘으로 잘못 보는 것을 막는다"""
    import cv2
    u, v = int(round(u)), int(round(v))
    p = img[max(0, v - 14):v + 4, max(0, u - 7):u + 8]
    if p.size == 0:
        return False
    h = cv2.cvtColor(p, cv2.COLOR_BGR2HSV).astype(int)
    H, on, n = h[..., 0], (h[..., 1] >= 70) & (h[..., 2] >= 40), float(p.shape[0] * p.shape[1])
    orange, red = (on & (H >= 6) & (H <= 28)).sum() / n, (on & ((H <= 4) | (H >= 168))).sum() / n
    green = (on & (H >= 36) & (H <= 95)).sum() / n
    if orange < .10 or orange < red or orange < green:
        return False
    return not (u < 12 and red > .10)               # 화면 왼쪽 끝은 노랗게 나와서 빨강이 주황처럼 보인다


def _dense(P, n=300):'''),
("        self.reset()\n\n    def reset(self):\n","        self.things = []                            # 집기 코드가 알려 주는 큐브와 수거함 [(X, Y, 반지름)]\n        self.reset()\n\n    def reset(self):\n        self.took = 0                               # 사선으로 돌아간 횟수\n"),
("    def known(self):\n",'''    def free(self):
        """멈춰서 집거나 둘러봐도 되는지. 갈림길 확인 중과 사선 위에서는 안 된다"""
        return self.mode == "road" or (self.mode == "diag" and self.pose is not None and
                                        self.pose[1] < MERGED_Y and _wrap(self.pose[2]) < -1.1)

    def rest(self, moved):
        """집기 코드가 멈췄다가 이어서 달리기 직전에 부른다. moved: 그 사이에 차체를 움직였는지"""
        self.t_last, self.cmd, self.near_n, self.raw = None, (0., 0.), 0, None
        if self.mode == "diag" and (moved or self.free()):      # 사선이 끝난 자리: 도로 모델이 이어서 간다
            self.mode, self.pose, self.passed, self.run = "road", None, True, 0.
        elif moved:
            self.mode, self.pose, self.guess = "road", None, None

    def missed_gate(self, q):
        """아직 길을 고르지 않았는데 갈림길 확인 자리를 지나쳐 서 있으면 물러날 거리. 아니면 0"""
        if self.passed or self.mode != "road" or q is None:
            return 0.
        if GATE_X[1] - .03 < q[0] < .62 and q[1] > .74 and abs(_wrap(q[2])) < .8:
            return min(.25, (q[0] - .37) / max(.6, math.cos(q[2])))
        return 0.

    def _thing_on(self, P):
        """차체가 길 P 를 따라갈 때 스치는 큐브나 수거함"""
        np = self.np
        for X, Y, r in self.things:
            if len(P) and float(np.hypot(P[:, 0] - X, P[:, 1] - Y).min()) < BODY_W + r:
                return X, Y
        return None

    def known(self):
'''),
("BOX_R, BOX_H =","BODY_W = 0.100                 # 차체 반폭 + 여유. 사선 옆의 큐브와 수거함을 볼 때 쓴다\nBOX_R, BOX_H ="),
("            if ok[0] and f[0] < .75:\n","            if ok[0] and f[0] < .75 and looks_cone(img, u, v):\n"),
("        if nb and db:\n",'''        P = self.path
        x, y = [float(t) for t in self.pose[:2]]
        i = int(((P[:, 0] - x) ** 2 + (P[:, 1] - y) ** 2).argmin())
        if nb and not db and self._thing_on(P[i:][P[i:, 1] > .30]) is not None:
            self.look_msg = "정상 경로에 콘, 사선 옆에 큐브나 수거함 (치워 주세요)"
            return 0., 0., "정지", self.look_msg
        if nb and db:
'''),
("            self.back_until = now + BACK_SEC if","            self.took += 1\n            self.back_until = now + BACK_SEC if"),
])
ed('drive_pick.py',[
("def stop_x(kind,",'''def off_normal(avoid, kind, X, Y):
    """매트 위 (X, Y)가 콘 때문에 못 가는 구간(노랑 ~ 주황)에서만 닿는 자리인지"""
    import numpy as np
    n = avoid.normal
    if float(np.hypot(n[:, 0] - X, n[:, 1] - Y).min()) > FAR[kind] + 0.05:
        return False
    L = avoid.loc_loop
    T = np.roll(L, -1, 0) - np.roll(L, 1, 0)
    h = np.arctan2(T[:, 1], T[:, 0])
    go = ~((L[:, 0] > 0.36) & (L[:, 1] > 0.70)) & ~((L[:, 0] > 0.78) & (L[:, 1] > 0.34))      # 사선으로 갈 때도 지나는 본선
    dx, dy = X - L[:, 0], Y - L[:, 1]
    x, y = dx * np.cos(h) + dy * np.sin(h), dx * np.sin(h) - dy * np.cos(h)
    return not (go & (x > -0.04) & (x < 0.20) & (np.abs(y) < FAR[kind])).any()


def stop_x(kind,'''),
("    def start_drive(self, size=0.03, dx=0.0, dz=0.0, speed=0.18, gain=0.10, trim=0.15, colors=\"\"):\n        \"\"\"colors: 옮길 색들 \"red,green,blue\" (비우면 모두)\"\"\"\n",
"    cone = False          # 노란 갈림길에서 콘을 보면 사선으로 우회한다\n\n    def start_drive(self, size=0.03, dx=0.0, dz=0.0, speed=0.18, gain=0.10, trim=0.15, colors=\"\", cone=False):\n        \"\"\"colors: 옮길 색들 \"red,green,blue\" (비우면 모두), cone: 콘 우회도 함께\"\"\"\n"),
("        self.want = None\n        self.colors = tuple(c for","        self.want, self.cone = None, bool(cone) and getattr(self.auto, \"avoid\", None) is not None\n        self.colors = tuple(c for"),
("        self.moved_any = False\n        old = [c","        self.moved_any = False\n        if self.cone:\n            self.auto.avoid.reset()\n            self.auto.fresh = False\n        old = [c"),
("    def _ride(self, kind, color):\n",'''    def _resume(self, moved=False):
        """선을 따라 (다시) 달린다. 콘 우회를 켰으면 갈림길에서 정한 길을 이어 간다"""
        sp, gain, trim = self.run
        if not self.cone:
            return self.auto.enable(sp, gain, False, trim)
        a = self.auto.avoid
        a.rest(moved)
        d = a.missed_gate(self._pose() or self.track.q)
        if d > 0.01:                                   # 콘을 확인하지 않은 채 갈림길을 지나쳐 있음
            self._say("갈림길에서 콘을 확인하려고 물러나는 중 (%.0fcm)" % (d * 100))
            self._straight(-d)
            a.rest(True)
        self.auto.enable(sp, gain, True, trim, keep=True)

    def _tell_route(self, what):
        """갈림길에서 하는 일을 GUI 글과 로그로 남긴다. 멈춰서 집어도 되는 곳이면 True"""
        a = self.auto.avoid
        s = self.auto.state
        if a.mode == "look":
            s = "갈림길에서 트래픽콘 확인하는 중" if a.look_msg == "갈림길 확인 중" else a.look_msg
        elif a.mode == "diag":
            s = "정상 경로에 콘이 있어 사선 길로 우회하는 중" if s == "주행 중" else s
        elif s == "주행 중":
            s = ""
        if s != self.route_msg and not (a.mode == "road" and s and s != "바로 앞에 콘"):
            if s:
                self._say(s)
            elif self.route_msg:
                self._say("선 따라 달리며 %s 찾는 중" % what)
            self.route_msg = s
        return a.free()

    def _ride(self, kind, color):
'''),
("        self.auto.enable(sp, self.run[1], False, self.run[2])\n        tp = on_mat = time.time()\n","        self.route_msg, took, free = \"\", self.auto.avoid.took if self.cone else 0, True\n        self._resume(True)\n        tp = on_mat = time.time()\n"),
("                step = (now - tp) * sp * M_PER_SPEED\n                w.moved(step, -K_W * (getattr(self.auto, \"steer\", STEER_ZERO) - STEER_ZERO) * (now - tp))\n                odo += step\n",
"""                l, r = getattr(self.auto, "out", (sp, sp))
                step = (now - tp) * (l + r) / 2.0 * M_PER_SPEED      # 갈림길에서 멈춰 있거나 물러나는 동안은 가지 않은 것으로 센다
                w.moved(step, -K_W * (getattr(self.auto, "steer", STEER_ZERO) - STEER_ZERO) * (now - tp) if l or r else 0.0)
                odo += max(0.0, step)
                if self.cone:
                    free = self._tell_route(what)
"""),
("                        if new and not told:  ","                        if new and not told and free:  "),
("                            if not w.arrived():\n                                self.auto.enable(sp, self.run[1], False, self.run[2])\n                            tp = on_mat = now = time.time()\n                known",
 "                            if not w.arrived():\n                                self._resume()\n                            tp = on_mat = now = time.time()\n                known"),
("                known = self.memo.known(kind, want)\n                if not told and (z","""                known = self.memo.known(kind, want)
                if self.cone and self.auto.avoid.took - took >= 2 and known and odo > 1.0 and free:
                    if all(off_normal(self.auto.avoid, kind, X, Y) for _, X, Y in known) and (kind == "bin" or len(known) == len(want)):
                        raise NotFound("%s 콘으로 막힌 길에만 있어 갈 수 없음 (콘을 치우고 다시 누르면 이어서 함)" % (what + ("가" if kind == "cube" else "이")))
                if not told and free and (z"""),
("                        if not w.arrived():\n                            self.auto.enable(sp, self.run[1], False, self.run[2])\n","                        if not w.arrived():\n                            self._resume()\n"),
("                if w.arrived():\n                    break\n","                if free and w.arrived():\n                    break\n"),
("        img, bins, self.fresh = np.ascontiguousarray(img), [], []\n","        img, bins, self.fresh = np.ascontiguousarray(img), [], []\n        if self.cone:                              # 사선으로 갈 때 부딪히지 않게 알려 준다\n            self.auto.avoid.things = [(X, Y, r) for k, r in ((\"bin\", 0.050), (\"cube\", 0.020)) for _, X, Y in self.memo.known(k, ORDER)]\n"),
("        import numpy as np\n        q, e = a._search(","        import numpy as np\n        if self.cone and a.mode == \"diag\" and a.pose is not None and self.auto.enabled:      # 사선에서는 이미 위치를 따라가고 있다\n            return self.track.add(tuple(float(v) for v in a.pose), time.time())\n        q, e = a._search("),
])
s=io.open('agv/diag_route.py',encoding='utf8',newline='').read(); 
a='        self.loc = Localizer(z["tex"], self.cam, z["loop"])\n'; a=a if a in s else a.replace('\n','\r\n'); assert s.count(a)==1
s=s.replace(a,a+a[:8]+'self.loc_loop = z["loop"]'+a[a.index(')')+0:].split(')')[-1]); io.open('agv/diag_route.py','w',encoding='utf8',newline='').write(s)
