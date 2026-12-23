exec(open('work_ui_1223/patch.py',encoding='utf8').read().split("ed('common/protocol.py'")[0])
ed('agv/drive_pick.py',("'달리며 옮기기' 를 누르면","'출발' 을 누르면"))
ed('agv/agv_client.py',("다시 '자동 모드' 를 누르면 재개","GUI 의 '출발' 을 누르면 다시 달림"))
ed('agv/diag_route.py',("self._tell_cone(self.raw[2])","self._tell_cone([o for o, r in zip(self.raw[2], self.raw[1]) if r[2] > .35])"))
ed('agv/auto_drive.py',('''"멈춤: %s" % self.state)''','''
                          "갈림길에서 멈춰 정상 경로에 트래픽콘이 있는지 확인 중" if self.state == "갈림길 확인 중" else "멈춤: %s" % self.state)'''))

f='gui/remote_gui.py'; s=open(f,encoding='utf8',newline='').read(); crlf='\r\n' in s; s=s.replace('\r\n','\n')
def cut(a,b,new):
    global s
    assert s.count(a)==1 and s.count(b)>=1,(a,s.count(a),s.count(b)); i=s.index(a); j=s.index(b,i); s=s[:i]+new+s[j:]
def rep(a,b):
    global s
    assert s.count(a)==1,(s.count(a),a); s=s.replace(a,b)
rep('''CSV로 저장
 F1605''','''CSV로 저장, 로그 창의 내용은 logs/log_*.txt 에도 바로바로 저장
 F1605''')
rep('''class MqttBridge''','''COLORS = (("red", "빨강", "#d32f2f"), ("green", "초록", "#2e7d32"), ("blue", "파랑", "#1565c0"))
BOTH_READY = False         # 트래픽콘 우회와 픽앤플레이스를 같이 켠 주행. JETANK 쪽이 준비되면 True 로 (agv_client.py 의 거절도 함께 풀 것)
AUTO_RANGE, PICK_RANGE = (0.05, 0.35), (0.12, 0.20)      # 자동 속도 범위, 픽앤플레이스 때의 범위 (drive_pick.py 의 제한과 같게)
STYLE = """
QWidget#root{background:#f3f5f8;}
QFrame#card{background:white;border:1px solid #d9dee6;border-radius:8px;}
QLabel#h{font-weight:bold;color:#1f2a3a;} QLabel#tip{color:#66707f;}
QPushButton{background:white;border:1px solid #b8c0cc;border-radius:6px;padding:4px 10px;color:#1f2a3a;}
QPushButton:pressed{background:#dfe6f0;} QPushButton:disabled{color:#a3abb7;background:#eceff3;border-color:#d9dee6;}
QPushButton#mode{font-weight:bold;padding:7px;} QPushButton#mode:checked{background:#1f3b64;color:white;border-color:#1f3b64;}
QPushButton#go{background:#2e7d32;color:white;font-weight:bold;border:none;} QPushButton#go:disabled{background:#b9cdbb;color:white;}
QPushButton#stop{background:#c62828;color:white;font-weight:bold;border:none;} QPushButton#stop:pressed{background:#8e1c1c;}
QCheckBox#task{font-weight:bold;color:#1f2a3a;spacing:7px;} QCheckBox#task:disabled{color:#a3abb7;}
QCheckBox#task::indicator{width:16px;height:16px;border-radius:9px;border:2px solid #8a94a3;background:white;}
QCheckBox#task::indicator:checked{border-color:#1565c0;background:qradialgradient(cx:.5,cy:.5,radius:.5,fx:.5,fy:.5,stop:0 #1565c0,stop:.55 #1565c0,stop:.65 white,stop:1 white);}
QCheckBox#task::indicator:disabled{border-color:#c6ccd5;}
QTabWidget::pane{border:1px solid #d9dee6;background:white;}
"""


class ColorButton(QtWidgets.QAbstractButton):
    """동그라미에 누른 순서(1, 2, 3)나 체크 표시가 나오는 색 고르기 버튼"""
    def __init__(self, text, color):
        super().__init__()
        self.color, self.mark = QtGui.QColor(color), ""
        self.setText(text)
        self.setFocusPolicy(Qt.NoFocus)
        self.setCursor(Qt.PointingHandCursor)

    def sizeHint(self):
        return QtCore.QSize(96, 32)

    def minimumSizeHint(self):
        return self.sizeHint()

    def set_mark(self, mark):
        self.mark = mark
        self.update()

    def paintEvent(self, _):
        g = QtGui.QPainter(self)
        g.setRenderHint(QtGui.QPainter.Antialiasing)
        c = self.color if self.isEnabled() else QtGui.QColor("#a3abb7")
        on = bool(self.mark)
        g.setPen(QtGui.QPen(c if on else QtGui.QColor("#c6ccd5"), 1.5))
        g.setBrush(QtGui.QColor("white"))
        g.drawRoundedRect(QtCore.QRectF(self.rect()).adjusted(1, 1, -1, -1), 7, 7)
        d = 22
        r = QtCore.QRectF(8, (self.height() - d) / 2.0, d, d)
        g.setPen(QtGui.QPen(c, 2))
        g.setBrush(c if on else QtGui.QColor("white"))
        g.drawEllipse(r)
        f = QtGui.QFont(self.font())
        f.setBold(True)
        g.setFont(f)
        if on:
            g.setPen(QtGui.QColor("white"))
            g.drawText(r, Qt.AlignCenter, self.mark)
        g.setPen(QtGui.QColor("#1f2a3a" if on and self.isEnabled() else "#8a94a3"))
        g.drawText(QtCore.QRectF(d + 14, 0, self.width() - d - 16, self.height()), Qt.AlignVCenter | Qt.AlignLeft, self.text())
        g.end()


class MqttBridge''')
rep('''    camera = Signal(bytes)
''','''    camera = Signal(bytes)
    event = Signal(bytes)
''')
rep('(P.TOPIC_CAMERA, 0)])','(P.TOPIC_CAMERA, 0), (P.TOPIC_EVENT, 1)])')
rep('''        elif msg.topic == P.TOPIC_STATUS:
''','''        elif msg.topic == P.TOPIC_EVENT:
            self.event.emit(bytes(msg.payload))
        elif msg.topic == P.TOPIC_STATUS:
''')
rep('self.resize(800, 480)','self.resize(1000, 530)')
rep('''        self.mqtt = MqttBridge()
''','''        self.log_file = None
        self.auto_on = self.pick_on = False      # 지금 달리는 중 / 픽앤플레이스 하는 중
        self.first_rx = True

        self.mqtt = MqttBridge()
''')
rep('''        self.mqtt.camera.connect(self.on_camera)
''','''        self.mqtt.camera.connect(self.on_camera)
        self.mqtt.event.connect(self.on_event)
''')
cut('''    def _build_ui(self''','''    # ------------------------------------------------------------- helpers
''',open('work_ui_1223/ui.txt',encoding='utf8').read())
cut('''    def log(self, text):''','''    def set_broker_state''','''    def log(self, text, bad=False):
        line = "[%s] %s" % (P.now_str()[11:19], text)
        self.log_view.appendPlainText(line)
        self.lb_last.setText(line)
        self.lb_last.setToolTip(line)
        self.lb_last.setStyleSheet("color:%s;" % ("#c62828" if bad else "#66707f"))
        try:                                     # 프로그램이 갑자기 꺼져도 남도록 한 줄씩 저장
            if self.log_file is None:
                if not os.path.isdir(LOG_DIR):
                    os.makedirs(LOG_DIR)
                self.log_file = open(os.path.join(LOG_DIR, "log_%s.txt" % datetime.datetime.now().strftime("%Y%m%d_%H%M%S")), "a", encoding="utf-8")
            self.log_file.write("%s %s\\n" % (P.now_str()[:10], line))
            self.log_file.flush()
        except (IOError, OSError):
            pass

''')
rep('"● Broker: %s" % text','"● 서버 %s" % text'); rep('"● AGV: %s" % text','"● JETANK %s" % text')
rep('''        self.log("AGV 상태: %s" % text)
        if text''','''        self.log("JETANK 프로그램 %s" % {"online": "켜짐", "offline": "꺼짐"}.get(text, text), text == "offline")
        if text''')
rep('''    def on_camera(self, jpg):''','''    def on_event(self, payload):
        """JETANK 가 보낸 진행 기록 (콘 인식, 우회 결정, 큐브 집음, 수거함에 넣음 등)"""
        try:
            text = str(json.loads(payload.decode("utf-8"))["text"])
        except (ValueError, KeyError, TypeError):
            return
        self.log("[JETANK] %s" % text, any(w in text for w in ("오류", "못 ", "멈춤", "놓침", "끊")))

    def on_camera(self, jpg):''')
rep('''            self.set_agv_state(False, "응답 없음 (%.0fs)" % gap)
''','''            self.set_agv_state(False, "응답 없음 (%.0f초)" % gap)
            self.lb_now.setText("JETANK 응답을 기다리는 중")
            if self.auto_on or self.pick_on:
                self.auto_on = self.pick_on = False
                self.refresh_auto()
''')
cut('''    def send_auto(self):''','''    def send_cmd(self''',open('work_ui_1223/cmd.txt',encoding='utf8').read())
rep('''            self.log("[버튼] %s -> publish %s" % (P.CMD_LABELS[cmd], payload))
        else:
            self.log("[버튼] %s 전송 실패: Broker 미연결" % P.CMD_LABELS[cmd])
''','''            self.log("[버튼] %s" % (note or P.CMD_LABELS[cmd]))
        else:
            self.log("[버튼] %s 보내지 못함: 서버에 연결되지 않음" % P.CMD_LABELS[cmd], True)
''')
rep('def send_cmd(self, cmd, arg=""):','def send_cmd(self, cmd, arg="", note=""):')
rep('''        self.send_cmd(cmd, arg)
''','''        self.send_cmd(cmd, arg, "" if cmd == "stop" else "%s (속도 %.2f, %s)" % (P.CMD_LABELS[cmd], speed, "%.1f초" % dur if dur else "정지할 때까지"))
''')
rep('''        self.set_agv_state(True, "온라인")
''','''        self.set_agv_state(True, "연결됨")
''')
cut('''        if d.get("manual_mode"):
            txt =''','''        # 명령 수행 확인''',open('work_ui_1223/sense.txt',encoding='utf8').read())
rep('''            self.log("[AGV] %s 명령 수신/수행 확인 %s" % (
                P.CMD_LABELS.get(self.pending.pop(ct), ct), d.get("msg", "")))''','''            self.log("[JETANK] %s 명령 받음. %s" % (
                P.CMD_LABELS.get(self.pending.pop(ct), ct), d.get("msg", "")))''')
rep('''            self.log("[AGV] %s 명령 거부: %s" % (P.CMD_LABELS.get(self.pending.pop(ct), ct), d["msg"]))''','''            self.log("[JETANK] %s 할 수 없음: %s" % (P.CMD_LABELS.get(self.pending.pop(ct), ct), d["msg"]), True)''')
rep('''            self.mqtt.stop()
            self.db.stop()
''','''            self.mqtt.stop()
            self.db.stop()
            if self.log_file:
                self.log_file.close()
''')
rep('''    # 한글 글꼴 지정''','''    app.setStyle("Fusion")
    # 한글 글꼴 지정''')
rep('''    w.show()
''','''    small = app.primaryScreen().availableGeometry().height() < 640      # Rpi5 1024x600 화면에서는 꽉 차게
    (w.showMaximized if small else w.show)()
''')
open(f,'w',encoding='utf8',newline='').write(s.replace('\n','\r\n') if crlf else s)
