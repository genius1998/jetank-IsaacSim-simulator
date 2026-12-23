# 사용: apply.py <agv 폴더>. 최신 agv 파일에 콘 우회 + 픽앤플레이스를 잇는 변경을 넣는다. 자리가 안 맞으면 파일을 바꾸기 전에 알려 준다
import io,sys
def ed(fn,reps):
    s=io.open(sys.argv[1]+'/'+fn,encoding='utf8',newline='').read(); nl='\r\n' if '\r\n' in s else '\n'; s=s.replace('\r\n','\n')
    for a,b in reps:
        assert s.count(a)==1,(fn,s.count(a),a[:70]); s=s.replace(a,b)
    io.open(sys.argv[1]+'/'+fn,'w',encoding='utf8',newline='').write(s.replace('\n',nl))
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
("            self.back_until = now + BACK_SEC +","            self.took += 1\n            self.back_until = now + BACK_SEC +"),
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
("    def start_drive(self, size=0.03, dx=0.0, dz=0.0, speed=0.18, gain=0.10, trim=0.15, colors=\"\", prio=False):\n",
"    cone = False          # 노란 갈림길에서 콘을 보면 사선으로 우회한다\n\n    def start_drive(self, size=0.03, dx=0.0, dz=0.0, speed=0.18, gain=0.10, trim=0.15, colors=\"\", prio=False, cone=False):\n"),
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
s=io.open(sys.argv[1]+'/diag_route.py',encoding='utf8',newline='').read(); 
a='        self.loc = Localizer(z["tex"], self.cam, z["loop"])\n'; a=a if a in s else a.replace('\n','\r\n'); assert s.count(a)==1
s=s.replace(a,a+a[:8]+'self.loc_loop = z["loop"]'+a[a.index(')')+0:].split(')')[-1]); io.open(sys.argv[1]+'/diag_route.py','w',encoding='utf8',newline='').write(s)

ed('diag_route.py',[
("        if self.mode == \"diag\" and (moved or self.free()):      # 사선이 끝난 자리: 도로 모델이 이어서 간다\n","        if self.mode == \"diag\" and moved:           # 사선이 끝난 자리에서 집고 돌아옴: 도로 모델이 이어서 간다\n"),
("        db = sum(any(self._dist(self.diag, c) < ON_PATH for c in v) for v in self.sure) * 2 >= n\n",
"        db = sum(any(self._dist(self.diag, c) < min(ON_PATH, self._dist(self.normal, c)) for c in v) for v in self.sure) * 2 >= n\n"),
("        if nb and not db and self._thing_on(","        if nb and self.want_here is not None and self.want_here(self.pose):\n            self.pick_first, self.look_msg = True, \"사선으로 가기 전에 가까운 것부터\"\n            return 0., 0., \"정지\", self.look_msg\n        if nb and not db and self._thing_on("),
("        self.took = 0   ","        self.pick_first = False                     # 정상 경로가 막혔는데 집을 것이 여기서 닿음: 집기 코드가 가져간다\n        self.took = 0   "),
("        self.things = []  ","        self.want_here = None                       # 집기 코드가 넣는 함수 (매트 위치) -> 여기서 집거나 놓을 것이 있는지\n        self.things = []  "),
("        self.t_last, self.cmd, self.near_n, self.raw = None, (0., 0.), 0, None\n","        self.t_last, self.cmd, self.near_n, self.raw, self.pick_first = None, (0., 0.), 0, None, False\n"),
])
ed('drive_pick.py',[
("                if free and w.arrived():\n                    break\n",
"""                if self.cone and self.auto.avoid.pick_first:      # 콘 때문에 사선으로 빠지면 지나치게 되는 것: 갈림길에 멈춘 채 다가간다
                    w.t = self._reach(kind, want, self.auto.avoid.pose, w.t) or w.t
                    if w.t is not None:
                        break
                if free and w.arrived():
                    break
"""),
("                    raise NotFound(\"끝까지 달려도 %s 못 찾음\" % (what","                    if self.cone and self.auto.avoid.took > took and known and all(off_normal(self.auto.avoid, kind, X, Y) for _, X, Y in known):\n                        raise NotFound(\"%s 콘으로 막힌 길에 있어 가지 못함\" % \"/\".join(KO[k[0]] + (\" 큐브는\" if kind == \"cube\" else \" 수거함은\") for k in known))\n                    raise NotFound(\"끝까지 달려도 %s 못 찾음\" % (what"),
("    def _near(self, kind, want, q):\n",'''    def _reach(self, kind, want, q, t=None):
        """갈림길에 멈춘 자리에서 조금만 다가가면 닿는, 기억한 것 -> 따라갈 값. 이미 여기서 놓쳤던 것은 빼고"""
        near = [(t[0],) + to_mat(q, t[1], t[2])] if t and t[3] >= CONFIRM and not self._is_cell(q, t[1], t[2], t[0], kind) else []
        for c, X, Y in near + self.memo.known(kind, want):
            x, y = to_body(q, X, Y)
            if 0.0 < x < 0.34 and abs(y) < 0.30 and not any(math.hypot(X - a, Y - b) < 0.10 for a, b in self.tried):
                return [c, x, y, CONFIRM]
        return None

    def _near(self, kind, want, q):
'''),
("        self._resume(True)\n        tp =","        if self.cone:\n            self.auto.avoid.want_here = lambda q: self._reach(kind, want, q, w.t) is not None\n        self._resume(True)\n        tp ="),
("        self.found = tuple(w.t)\n","        self.found = tuple(w.t)\n        if self.cone and self.auto.avoid.pick_first:\n            self.tried.append(to_mat(self.auto.avoid.pose, w.t[1], w.t[2]))\n"),
("        self.moved_any = False\n        if self.cone:","        self.moved_any, self.tried = False, []\n        if self.cone:"),
("        if self.cone and a.mode == \"diag\" and a.pose is not None and self.auto.enabled: ","        if self.cone and a.mode == \"diag\" and a.pose is not None: "),
("        return self.track.add(tuple(float(v) for v in q) if e <= POSE_ERR else None, time.time())\n",
"""        k = self.track
        if self.cone and k.q is not None and time.time() - k.t < 3.0:      # 방금 있던 자리 둘레도 비슷하게 맞으면 그쪽이 맞다 (모서리에서 엉뚱한 곳에 붙는 일이 있음)
            p, e2 = a.loc.refine(k.q, a.loc.observe(np.ascontiguousarray(img)), 8)
            if e2 < e + 0.04 and math.hypot(p[0] - k.q[0], p[1] - k.q[1]) < 0.09:
                q, e = p, e2
        return self.track.add(tuple(float(v) for v in q) if e <= POSE_ERR else None, time.time())
"""),
("                    self.memo.add(kind, o[\"color\"], X, Y, 0.75) ","                    self.memo.add(kind, o[\"color\"], X, Y, 1.5 if self.cone and self.auto.out == (0.0, 0.0) else 0.75) "),
])
ed('diag_route.py',[
("        self.took = 0   ","        self.ask_scan, self.scanned = False, False  # 사선으로 가기 전에 집기 코드가 사선 쪽을 둘러보게 한다\n        self.took = 0   "),
("        self.checked = False\n        self.cones,","        self.checked, self.ask_scan, self.scanned = False, False, False\n        self.cones,"),
("        if now - self.t_look < .3:  ","        if self.ask_scan:                           # 집기 코드가 카메라를 돌리는 중\n            return wait\n        if now - self.t_look < .3:  "),
("        if nb and self.want_here is not None and self.want_here(self.pose):\n","        if nb and self.want_here is not None and not self.scanned:\n            self.ask_scan = True\n            return wait\n        if nb and self.want_here is not None and self.want_here(self.pose):\n"),
])
ed('drive_pick.py',[
("                if self.cone and self.auto.avoid.pick_first:      #","                if self.cone and self.auto.avoid.ask_scan:\n                    self._peek()\n                    self._resume()\n                    tp = on_mat = time.time()\n                    continue\n                if self.cone and self.auto.avoid.pick_first:      #"),
("        if self.cone:                              # 사선으로 갈 때 부딪히지 않게 알려 준다\n            self.auto.avoid.things = [(X, Y, r) for k, r in ((\"bin\", 0.050), (\"cube\", 0.020)) for _, X, Y in self.memo.known(k, ORDER)]\n","        self._tell_things()\n"),
("    def _confirm(self, p):\n",'''    def _tell_things(self):
        """사선으로 갈 때 부딪히지 않게, 기억한 것들의 자리를 갈림길 코드에 알려 준다"""
        if self.cone:
            self.auto.avoid.things = [(X, Y, r) for k, r in (("bin", 0.050), ("cube", 0.020)) for _, X, Y in self.memo.known(k, ORDER)]

    def _peek(self):
        """정상 경로에 콘이 있음: 사선으로 들어가기 전에 왼쪽 앞을 둘러본다. 갈림길에서는 이쪽이 화면 밖이다"""
        a = self.auto.avoid
        self.auto.disable()
        self._say("정상 경로에 콘이 있어 사선 쪽을 둘러보는 중")
        self._sleep(0.3)
        q = tuple(float(v) for v in a.pose)
        for y in (30.0, 70.0):
            self._go({1: min(A.YAW_MAX, self.drive[1] + y)}, 220)
            for k, c, fx, fy in self._look_all():
                if not self._is_cell(q, fx, fy, c, k):
                    X, Y = to_mat(q, fx, fy)
                    self.memo.add(k, c, X, Y, CONFIRM)
                    self.log("[PICK] 사선 쪽에 %s %s (매트 %.2f, %.2f)" % (KO[c], "큐브" if k == "cube" else "수거함", X, Y))
        self._go({1: self.drive[1]}, 220)
        self._go({1: self.drive[1]}, 60)
        self._sleep(0.3)
        self._tell_things()
        self._fresh()
        a.pose = a.pose * 0 + q      # 서 있었으니 자리는 둘러보기 전 그대로
        a.ask_scan, a.scanned, a.votes, a.sure, a.t_look = False, True, [], [], time.time()

    def _confirm(self, p):
'''),
])

ed('drive_pick.py',[
("            p = plan(fx, fy, face, self.drive[1], others) or","""            if self.cone and self.now is not None:         # 갈림길 옆에서 집을 때 콘 쪽으로 가지 않게
                for X, Y in self.auto.avoid.known():
                    x, y = to_body(self.now, X, Y)
                    if clear(0, 0, x, y, 0.06):
                        others.append((x, y, 0.06))
            p = plan(fx, fy, face, self.drive[1], others) or"""),
])
ed('drive_pick.py',[
("                        if (k, c) != (\"cube\", o[0]) and clear(0, 0, x, y, r):\n                            others.append((x, y, r))\n",
"                        if (k, c) != (\"cube\", o[0]):\n                            others.append((x, y, r))\n"),
("                    if clear(0, 0, x, y, 0.06):\n                        others.append((x, y, 0.06))\n","                    others.append((x, y, 0.06))\n"),
("            p = plan(fx, fy, face, self.drive[1], others) or plan(fx, fy, face, self.drive[1], others, 10.0)\n",
"""            p = None
            for k in (1.0, 0.75):                          # 길이 없으면 둘레 물건과의 여유를 조금 줄여서 다시 찾는다
                near = [(x, y, t) for x, y, t in ((x, y, min(k * r, gap(x, y) - 0.003)) for x, y, r in others) if t > 0]      # 이미 가까운 것에는 더 가까워지지만 않게
                p = p or plan(fx, fy, face, self.drive[1], near) or plan(fx, fy, face, self.drive[1], near, 10.0)
"""),
("def clear(x, y, ox, oy, pad):",'''def gap(ox, oy):
    """지금 차체와 (ox, oy) 사이 거리"""
    return math.hypot(max(-0.135 - ox, ox - 0.07, 0.0), max(abs(oy) - 0.0925, 0.0))


def clear(x, y, ox, oy, pad):'''),
])
ed('diag_route.py',[
('        if nb and db:\n','        if nb and db:\n            if self.look_msg[:3] != "두 길":              # 처음 한 번만 자리를 남긴다\n                self.log("[갈림길] 두 길 모두 콘: 내 자리 (%.2f, %.2f, %.0f도) 오차 %.3f, 콘 %s" % (self.pose[0], self.pose[1], math.degrees(self.pose[2]), self.err, ["%.2f,%.2f" % tuple(c) for c in cs]))\n            q, e = self._search(img, self.near_cand, 5)      # 자리를 조금 잘못 알면 정상 경로의 콘이 사선 위로 보인다: 다시 찾아본다\n            if e < self.err - .01 and math.hypot(q[0] - x, q[1] - y) > .02:\n                self.log("[갈림길] 자리를 고침 (%.2f, %.2f, %.0f도) 오차 %.3f" % (q[0], q[1], math.degrees(q[2]), e))\n                self.pose, self.err = q, e\n                return wait\n'),
])
ed('drive_pick.py',[
("            return self.track.add(tuple(float(v) for v in a.pose), time.time())\n",
"""            if self.auto.enabled and self.auto.out != (0.0, 0.0):
                return self.track.add(tuple(float(v) for v in a.pose), time.time())
            img = np.ascontiguousarray(img)                # 서 있을 때는 코스 전체에서 다시 찾아 확인한다. 자리가 틀리면 매트의 색 칸을 수거함으로 본다
            (q, e), (p, e2) = a._search(img, a.all_cand, 6), a.loc.refine(a.pose, a.loc.observe(img), 8)
            if e < e2 - 0.03 and math.hypot(q[0] - p[0], q[1] - p[1]) > 0.03:
                self.log("[PICK] 사선에서 자리를 고침 (%.2f, %.2f, %.0f도) 오차 %.2f -> (%.2f, %.2f, %.0f도) 오차 %.2f" % (p[0], p[1], math.degrees(p[2]), e2, q[0], q[1], math.degrees(q[2]), e))
                self.track.q, a.pose = None, q
            else:
                a.pose = p
            return self.track.add(tuple(float(v) for v in a.pose), time.time())
"""),
])

ed('drive_pick.py',[
("    def _tell_things(self):\n",'''    def _fresh(self):
        """카메라가 앞으로 다 돌아온 뒤에 찍힌 화면이 올 때까지 기다린다. 도는 중에 찍힌 화면으로는 자리를 틀리게 안다"""
        self._sleep(0.2)
        last, got, t0 = self.get_image(), 0, time.time()
        while got < 2 and time.time() - t0 < 2.0:
            self._sleep(0.02)
            img = self.get_image()
            if img is not None and img is not last:
                last, got = img, got + 1

    def _tell_things(self):
'''),
("                            self._confirm(new[0])\n","                            self._confirm(new[0])\n                            if self.cone:\n                                self._fresh()\n"),
("        a = self.auto.avoid\n        a.rest(moved)\n","        self._fresh()\n        a = self.auto.avoid\n        a.rest(moved)\n"),
])
