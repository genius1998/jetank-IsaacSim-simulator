import io,sys
def ed(f,*prs):
    s=open(f,encoding='utf8',newline='').read(); crlf='\r\n' in s; s=s.replace('\r\n','\n')
    for a,b in prs:
        assert s.count(a)==1,(f,s.count(a),a[:70]); s=s.replace(a,b)
    open(f,'w',encoding='utf8',newline='').write(s.replace('\n','\r\n') if crlf else s)
ed('common/protocol.py',
('TOPIC_CLOCK = "agv/clock" ','TOPIC_EVENT = "agv/event"       # AGV 가 지금 한 일 (콘 인식, 우회 결정, 큐브 집음 등) -> GUI 로그\nTOPIC_CLOCK = "agv/clock" '),
('def make_sensing(','''def make_event(text):
    """진행 기록(JSON 문자열) 생성"""
    return json.dumps({"time": now_str(), "text": text}, ensure_ascii=False)


def make_sensing('''))
ed('agv/pick_place.py',
('''    k = 0                     # 몇 번째''','''    tell = staticmethod(lambda s: None)      # 진행 기록을 GUI 로 보내는 함수 (Agv 가 지정)

    k = 0                     # 몇 번째'''),
('''        self.state = msg
        self.log("[PICK] %s" % msg)
''','''        self.state = msg
        self.log("[PICK] %s" % msg)
        self.tell(msg)
'''),
('''        self.state = s
        self.log("[PICK] %s" % s)
''','''        self.state = s
        self.log("[PICK] %s" % s)
        self.tell(s)
'''),
('''            return color, yaw, r, z
        self._home_job()''','''            self.tell("%s 큐브를 집었음" % KO.get(color, color))
            return color, yaw, r, z
        self._home_job()'''))
ed('agv/drive_pick.py',
('''        self.fresh = []
        self.memo''','''        self.fresh, self.prio = [], False
        self.memo'''),
('''gain=0.10, trim=0.15, colors=""):
        """colors: 옮길 색들 "red,green,blue" (비우면 모두)"""''','''gain=0.10, trim=0.15, colors="", prio=False):
        """colors: 옮길 색들 "red,green,blue" (비우면 모두). prio: 적은 순서대로 옮긴다 (아니면 먼저 보이는 큐브부터)"""'''),
('''        self.colors = tuple(c for c in ORDER if c in colors.split(",")) or ORDER
''','''        self.colors = tuple(c for c in ORDER if c in colors.split(",")) or ORDER
        if prio:
            self.colors = tuple(sorted(self.colors, key=lambda c: colors.split(",").index(c) if c in colors.split(",") else 9))
        self.prio = bool(prio) and len(self.colors) > 1
'''),
('''        color, at = self._holding(), (0.0, 0.0, 0.0)
''','''        if self.prio:
            self.tell("옮길 순서: %s" % " → ".join(KO[c] for c in left))
        skipped = []                                       # 순서대로 옮길 때: 한 바퀴 돌아도 없어서 뒤로 미룬 색
        color, at = self._holding(), (0.0, 0.0, 0.0)
'''),
('''                    self._ride("cube", tuple(left) + tuple(c for c in old if c not in left))
                except NotFound as e:
''','''                    self._ride("cube", (left[0],) if self.prio else tuple(left) + tuple(c for c in old if c not in left))
                except NotFound as e:
                    if self.prio:
                        skipped.append(left[0])
                        left.append(left.pop(0))           # 맨 뒤로 미루고 다음 순위로
                        if left[0] not in skipped:
                            self._say("%s 큐브가 한 바퀴를 돌아도 없어서 다음 순위 %s 큐브로 넘어감" % (KO[left[-1]], KO[left[0]]))
                            continue
'''),
('''                self.log("[PICK] 지금까지 담은 색: %s" % ", ".join(KO[c] for c in done))
''','''                skipped = []                               # 하나 옮긴 뒤에는 미뤘던 색도 한 번 더 찾아본다
                self.log("[PICK] 지금까지 담은 색: %s" % ", ".join(KO[c] for c in done))
                self.tell("%s 큐브를 수거함에 넣었음 (지금까지 담은 색: %s)" % (KO[color], ", ".join(KO[c] for c in done)))
'''),
('''        lap = LAP / 2 if self.moved_any and kind == "cube" else LAP ''','''        lap = LAP / 2 if (self.moved_any or self.prio) and kind == "cube" else LAP '''))
ed('agv/auto_drive.py',
('''        self.set_tilt = None  ''','''        self.tell = lambda s: None         # 진행 기록을 GUI 로 보내는 함수 (Agv 가 지정)
        self.told = ""
        self.set_tilt = None  '''),
('''        self.line_t = time.time()
        self.enabled = True
''','''        self.line_t = time.time()
        self.told = "주행 중"
        self.enabled = True
'''),
('''                self.avoid = DiagDriver(mp, cp, dev, half, self.log)
''','''                self.avoid = DiagDriver(mp, cp, dev, half, self.log)
                self.avoid.tell = lambda s: self.tell(s)
'''),
('''                self.log("[AUTO] 일시 정지: %s" % why)
''','''                self.log("[AUTO] 일시 정지: %s" % why)
                self.tell("주행 멈춤: %s" % why)
'''),
('''            self.log("[AUTO] 재개")
''','''            self.log("[AUTO] 재개")
            self.tell("주행 다시 시작")
'''),
('''                self.log("[AUTO] 주행 오류 -> 정지, 자동 모드 해제: %s" % e)
''','''                self.log("[AUTO] 주행 오류 -> 정지, 자동 모드 해제: %s" % e)
                self.tell("주행 오류로 멈춤: %s" % e)
'''),
('''            n += 1 if done else 0
''','''            n += 1 if done else 0
            if done and self.state != self.told:      # 멈춘 이유와 다시 출발한 것을 한 번씩만 기록
                self.told = self.state
                self.tell("다시 주행" if self.state == "주행 중" else "멈춤: %s" % self.state)
'''))
ed('agv/diag_route.py',
('''        self.np, self.log = np, log
''','''        self.np, self.log = np, log
        self.tell = lambda s: None                  # 진행 기록을 GUI 로 보내는 함수 (AutoDriver 가 지정)
'''),
('''        self.raw, self.view = None, None ''','''        self.cone_n, self.cone_told = 0, False      # 진행 기록용: 콘이 이어서 보인 화면 수
        self.raw, self.view = None, None '''),
('''        if self.raw is not None:
            try:
''','''        if self.raw is not None:
            self._tell_cone(self.raw[2])
            try:
'''),
('''    def _road(self, img, now, dt, speed):
''','''    def _tell_cone(self, seen):
        """콘이 이어서 세 번 보이면 한 번만 기록하고, 한동안 안 보이면 다음 콘을 기다린다"""
        self.cone_n = min(self.cone_n + 1, 12) if seen else max(self.cone_n - 1, 0)
        if self.cone_n == 0:
            self.cone_told = False
        elif self.cone_n >= 3 and not self.cone_told:
            self.cone_told, self.cone_n = True, 12
            self.tell("트래픽콘 인식 (카메라 앞 약 %.0fcm)" % (min(math.hypot(f, r) for f, r in seen) * 100))

    def _road(self, img, now, dt, speed):
'''),
('''        self.passed, self.run, self.prior = True, 0., 0
        if nb:''','''        self.tell("정상 경로에 트래픽콘이 있어서 사선 길로 우회하기로 결정" if nb else "정상 경로에 트래픽콘이 없어서 그대로 주행하기로 결정")
        self.passed, self.run, self.prior = True, 0., 0
        if nb:'''),
('''            self.log("[갈림길] 본선 합류")
''','''            self.log("[갈림길] 본선 합류")
            self.tell("사선 길을 지나 원래 경로로 돌아옴")
'''))
ed('agv/agv_client.py',
('''                self.pick = DrivePick(self._pick_image, self.safe_stop, self._pick_done, self.auto, self._auto_motors)
''','''                self.pick = DrivePick(self._pick_image, self.safe_stop, self._pick_done, self.auto, self._auto_motors)
                self.pick.tell = self.event
'''),
('''            self.auto.set_tilt = self._camera_tilt
''','''            self.auto.set_tilt = self._camera_tilt
            self.auto.tell = self.event
'''),
('''        self.cam_msg = ""
        self.connected = False
''','''        self.cam_msg = ""
        self.last_event = ("", 0.0)
        self.connected = False
'''),
('''            new.away, new.state = self.pick.away, self.pick.state
''','''            new.away, new.state, new.tell = self.pick.away, self.pick.state, self.event
'''),
('''        if not self.manual_mode:
            self.report(cmd, t, 0, "자동 주행 중에는 집기 불가, 수동 모드를 먼저 누르세요")
            return
''','''        tour = cmd == "mode_auto"        # 자동 모드의 픽앤플레이스
        if not tour and self.auto.enabled and not self.auto.paused and not self.pick.busy:
            self.report(cmd, t, 0, "자동 주행 중에는 사용 불가, 정지를 먼저 누르세요")
            return
        if cmd == "pick_place" and not self.manual_mode:
            self.report(cmd, t, 0, "제자리 집기는 수동 모드에서만 됩니다")
            return
'''),
('''        self.safe_stop()
        self._pick_reload()
''','''        if self.auto.enabled and not self.pick.busy:
            self.auto.disable()
        self.safe_stop()
        self._pick_reload()
'''),
('''*(v[3:] + [args.get("colors", "")])) if cmd == "drive_pick" else \\
''','''*(v[3:] + [args.get("colors", ""), args.get("prio", "0") == "1"])) if tour or cmd == "drive_pick" else \\
'''),
('''            self.pick_cmd = old
        self.report(cmd, t, 0 if why else 1, why or "%s 시작" % P.CMD_LABELS[cmd])
''','''            self.pick_cmd = old
        elif tour:
            self.manual_mode = False
        self.report(cmd, t, 0 if why else 1, why or "%s 시작" % ("자동 모드: 픽앤플레이스" if tour else P.CMD_LABELS[cmd]))
'''),
('''        elif self.pick and self.pick.away and cmd in ("mode_auto", "camera_init"):
''','''        elif self.pick and self.pick.away and (cmd == "camera_init" or cmd == "mode_auto" and args.get("pick", "0") != "1"):
'''),
('''                self.report(cmd, t, 0, "자동 주행 불가: %s" % self.auto.error)
                return
''','''                self.report(cmd, t, 0, "자동 주행 불가: %s" % self.auto.error)
                return
            if args.get("pick", "0") == "1":
                if args.get("cone", "0") == "1":
                    self.report(cmd, t, 0, "트래픽콘 우회와 픽앤플레이스를 같이 하는 주행은 준비 중")
                else:
                    self._pick_command(cmd, t, args)
                return
'''),
('''            self.report(cmd, t, 1, "자동 주행 정지 (다시 '자동 모드' 로 재개)")
''','''            self.report(cmd, t, 1, "정지함 ('출발' 을 누르면 다시 달림)")
'''),
('''    def report(self, cmd, cmd_time, finished, msg):
''','''    def event(self, text):
        """지금 한 일을 GUI 로그로 보낸다. 같은 말이 바로 이어지면 한 번만. 실패해도 주행에는 영향 없음"""
        now = time.time()
        if text == self.last_event[0] and now - self.last_event[1] < 5.0:
            return
        self.last_event = (text, now)
        try:
            if self.connected:
                self.client.publish(P.TOPIC_EVENT, P.make_event(text), qos=1)
        except Exception as e:
            print("[AGV] 진행 기록 전송 실패: %s" % e)

    def report(self, cmd, cmd_time, finished, msg):
'''))
