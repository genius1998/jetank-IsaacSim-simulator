exec(open('patch.py',encoding='utf8').read().split("ed('auto_drive.py'")[0])
ed('diag_route.py',[
("        if self.mode == \"diag\" and (moved or self.free()):      # 사선이 끝난 자리: 도로 모델이 이어서 간다\n","        if self.mode == \"diag\" and moved:           # 사선이 끝난 자리에서 집고 돌아옴: 도로 모델이 이어서 간다\n"),
("        db = sum(any(self._dist(self.diag, c) < ON_PATH for c in v) for v in self.votes) * 2 >= n\n",
"        db = sum(any(self._dist(self.diag, c) < min(ON_PATH, self._dist(self.normal, c)) for c in v) for v in self.votes) * 2 >= n\n"),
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
("                    self.checked = False\n","                    self.checked, self.ask_scan, self.scanned = False, False, False\n"),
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
        a.ask_scan, a.scanned, a.votes, a.t_look = False, True, [], time.time()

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
"""                        for pad in (r, 0.75 * r):          # 이미 가까이 있는 것도 빼지 않고, 여유만 줄여서 피한다
                            if (k, c) != ("cube", o[0]) and clear(0, 0, x, y, pad):
                                others.append((x, y, pad))
                                break
"""),
])
ed('drive_pick.py',[
("        if 0.4 < real / deg < 2.0:\n","        if 0.4 < real / deg < 2.0 and abs(deg) >= 15.0:      # 조금 돈 것은 재는 오차가 커서, 도는 빠르기를 고치는 데 쓰지 않는다\n"),
])
