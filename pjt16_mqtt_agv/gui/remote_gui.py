# -*- coding: utf-8 -*-
"""PJT16 GUI 원격 제어기 (MQTT)

PC  : PySide6  (python remote_gui.py)
Rpi5: PySide2  (python3 remote_gui.py)   <- 같은 코드, 아래 Qt 호환 import로 이식

기능
 F1601  이동 버튼 -> commandData publish, 클릭 이력 로그
 F1602  sensingData subscribe -> sensingTable 실시간 표시 (최근 N개 유지)
 F1603  PySide6 / PySide2 양쪽에서 동작
 F1604  종료 시 수신한 sensingData 전체를 CSV로 저장, 로그 창의 내용은 logs/log_*.txt 에도 바로바로 저장
 F1605  자동/수동 모드 전환, Broker 연결 실패/재연결, AGV 무응답, 잘못된 데이터 처리
"""
import os
import sys
import csv
import json
import argparse
import datetime

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "common"))
import protocol as P  # noqa: E402
import cloud_db as CDB  # noqa: E402

# ---- Qt 호환 import (PC: PySide6, Rpi5: PySide2) -------------------------
try:
    from PySide6 import QtCore, QtGui, QtWidgets
    QT_BINDING = "PySide6"
except ImportError:
    from PySide2 import QtCore, QtGui, QtWidgets
    QT_BINDING = "PySide2"

Qt = QtCore.Qt
Signal = QtCore.Signal

MAX_ROWS = 15              # sensingTable 에 유지할 최근 데이터 개수
AGV_TIMEOUT_SEC = 3.0      # 이 시간 동안 sensingData 가 없으면 AGV 무응답
LOG_DIR = os.path.join(HERE, "logs")
COL_LABELS = {"cpu_temp": "CPU℃", "gpu_temp": "GPU℃", "wifi_dbm": "Wi-Fi dBm", "battery_v": "배터리V",
              "cpu_load": "CPU%", "manual_mode": "수동", "last_cmd": "명령", "cmd_string": "명령", "arg_string": "인자"}


COLORS = (("red", "빨강", "#d32f2f"), ("green", "초록", "#2e7d32"), ("blue", "파랑", "#1565c0"))
BOTH_READY = True          # 트래픽콘 우회와 픽앤플레이스를 같이 켠 주행을 할 수 있는지
AUTO_RANGE, PICK_RANGE = (0.05, 0.35), (0.12, 0.35)      # 자동 속도 범위, 픽앤플레이스 때의 범위 (drive_pick.py 의 제한과 같게)
LINK_POW = 0.8           # 연동: 조향 강도 = 비율 x 속도^0.8 (실물에서 잘 된 0.18:0.10 과 0.30:0.15 를 지난다)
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


class MqttBridge(QtCore.QObject):
    """paho 네트워크 스레드 -> Qt 메인 스레드로 신호 전달"""
    connected = Signal(bool, str)
    sensing = Signal(bytes)
    agv_status = Signal(str)
    camera = Signal(bytes)
    event = Signal(bytes)

    def __init__(self):
        super().__init__()
        self.client = None
        self.is_connected = False

    def start(self, host, port):
        self.stop()
        cid = "pjt16-gui-%d" % os.getpid()
        c = P.new_client(cid)
        c.on_connect = self._on_connect
        c.on_disconnect = self._on_disconnect
        c.on_message = self._on_message
        c.reconnect_delay_set(min_delay=1, max_delay=5)   # 자동 재연결
        self.client = c
        try:
            c.connect_async(host, port, keepalive=P.KEEPALIVE)
            c.loop_start()
        except Exception as e:  # 잘못된 주소 등
            self.client = None
            self.connected.emit(False, "연결 시작 실패: %s" % e)

    def stop(self):
        if self.client is not None:
            try:
                self.client.disconnect()
                self.client.loop_stop()
            except Exception:
                pass
            self.client = None
        self.is_connected = False

    def publish(self, topic, payload):
        if self.client is None or not self.is_connected:
            return False
        info = self.client.publish(topic, payload, qos=1)
        return info.rc == 0

    # --- paho callbacks (네트워크 스레드) ---
    def _on_connect(self, client, userdata, flags, rc, properties=None):
        if P.rc_failed(rc):
            self.is_connected = False
            self.connected.emit(False, "Broker 연결 거부: %s" % rc)
            return
        self.is_connected = True
        client.subscribe([(P.TOPIC_SENSING, 0), (P.TOPIC_STATUS, 1), (P.TOPIC_CAMERA, 0), (P.TOPIC_EVENT, 1)])
        client.publish(P.TOPIC_CLOCK, P.now_str())
        self.connected.emit(True, "Broker 연결 성공")

    def _on_disconnect(self, client, userdata, *args):
        self.is_connected = False
        self.connected.emit(False, "Broker 연결 끊김 (자동 재연결 시도 중)")

    def _on_message(self, client, userdata, msg):
        if msg.topic == P.TOPIC_SENSING:
            self.sensing.emit(bytes(msg.payload))
        elif msg.topic == P.TOPIC_CAMERA:
            self.camera.emit(bytes(msg.payload))
        elif msg.topic == P.TOPIC_EVENT:
            self.event.emit(bytes(msg.payload))
        elif msg.topic == P.TOPIC_STATUS:
            self.agv_status.emit(msg.payload.decode("utf-8", "replace"))


class RemoteController(QtWidgets.QMainWindow):
    db_status = Signal(bool, str)   # 업로드 스레드 -> UI

    def __init__(self, host, port, firebase_key=None, sensing_every=5):
        super().__init__()
        self.setWindowTitle("PJT16 AGV 원격 제어기 (%s)" % QT_BINDING)
        self.resize(1000, 530)
        self.records = []             # F1604: 종료 시 저장할 전체 수신 데이터
        self.last_rx = None
        self.last_cam = None
        self.pending = {}             # 명령 time -> cmd (수행 확인용)

        self.log_file = None
        self.auto_on = self.pick_on = False      # 지금 달리는 중 / 픽앤플레이스 하는 중
        self.first_rx, self.agv_ver = True, None      # agv_ver: JETANK 프로그램 판 번호 (연결 전에는 None)

        self.mqtt = MqttBridge()
        self.mqtt.connected.connect(self.on_connected)
        self.mqtt.sensing.connect(self.on_sensing)
        self.mqtt.agv_status.connect(self.on_agv_status)
        self.mqtt.camera.connect(self.on_camera)
        self.mqtt.event.connect(self.on_event)

        self._build_ui(host, port)

        # Cloud Database (Firestore): 명령은 전부, 센싱은 N개마다 1개 업로드 (무료 쓰기 한도 고려)
        self.sensing_every = max(1, int(sensing_every))
        self.sensing_count = 0
        self.db = CDB.FirestoreUploader(firebase_key, on_status=self.db_status.emit)
        if firebase_key == "-":           # --no-db
            self.db.key_path = None
        self.db_status.connect(self.on_db_status)
        self.db.start()

        self.watchdog = QtCore.QTimer(self)
        self.watchdog.timeout.connect(self.check_agv_alive)
        self.watchdog.start(500)

        # AGV 시계 보정용 기준 시간 송신 (10초마다)
        self.clock_timer = QtCore.QTimer(self)
        self.clock_timer.timeout.connect(lambda: self.mqtt.publish(P.TOPIC_CLOCK, P.now_str()))
        self.clock_timer.start(10000)

        self.connect_broker()

    # ------------------------------------------------------------------ UI
    @staticmethod
    def _text(s, name="tip"):
        lb = QtWidgets.QLabel(s)
        lb.setObjectName(name)
        lb.setWordWrap(name == "tip")
        return lb

    @staticmethod
    def _button(text, tip="", name="", h=32):
        b = QtWidgets.QPushButton(text)
        b.setObjectName(name)
        b.setToolTip(tip)
        b.setMinimumHeight(h)
        b.setFocusPolicy(Qt.NoFocus)       # 스페이스 키가 버튼을 누르지 않고 항상 정지로 쓰이게
        return b

    @staticmethod
    def _spin(lo, hi, step, val, dec=2, suffix=""):
        sp = QtWidgets.QDoubleSpinBox()
        sp.setRange(lo, hi)
        sp.setSingleStep(step)
        sp.setDecimals(dec)
        sp.setValue(val)
        sp.setSuffix(suffix)
        sp.setMinimumHeight(28)
        return sp

    @staticmethod
    def _card(layout):
        f = QtWidgets.QFrame()
        f.setObjectName("card")
        layout.setContentsMargins(10, 7, 10, 7)
        layout.setSpacing(5)
        f.setLayout(layout)
        return f

    def _build_ui(self, host, port):
        central = QtWidgets.QWidget()
        central.setObjectName("root")
        self.setCentralWidget(central)
        self.setStyleSheet(STYLE)
        root = QtWidgets.QVBoxLayout(central)
        root.setContentsMargins(8, 6, 8, 5)
        root.setSpacing(5)

        # 맨 위: 연결 상태. 주소는 '연결 설정' 을 눌렀을 때만 보인다
        top = QtWidgets.QHBoxLayout()
        self.lb_broker, self.lb_agv = QtWidgets.QLabel(), QtWidgets.QLabel()
        self.lb_batt = self._text("배터리 -", "h")
        self.lb_db = QtWidgets.QLabel("● DB: -")
        for w in (self.lb_broker, self.lb_agv, self.lb_batt, self.lb_db):
            top.addWidget(w)
            top.addSpacing(10)
        top.addStretch(1)
        self.net_box = QtWidgets.QWidget()
        nb = QtWidgets.QHBoxLayout(self.net_box)
        nb.setContentsMargins(0, 0, 0, 0)
        nb.addWidget(QtWidgets.QLabel("서버(Broker) 주소"))
        self.ed_host = QtWidgets.QLineEdit(host)
        self.ed_host.setFixedWidth(120)
        self.ed_port = QtWidgets.QSpinBox()
        self.ed_port.setRange(1, 65535)
        self.ed_port.setValue(port)
        self.btn_conn = self._button("연결", h=26)
        self.btn_conn.clicked.connect(self.toggle_connect)
        for w in (self.ed_host, self.ed_port, self.btn_conn):
            nb.addWidget(w)
        self.net_box.hide()
        top.addWidget(self.net_box)
        b = self._button("연결 설정", "서버(Broker) 주소를 바꾸거나 연결을 끊고 다시 맺을 때", h=26)
        b.clicked.connect(lambda: self.net_box.setVisible(self.net_box.isHidden()))
        top.addWidget(b)
        root.addLayout(top)

        body = QtWidgets.QHBoxLayout()
        body.setSpacing(8)
        root.addLayout(body, 1)
        left_w = QtWidgets.QWidget()
        left_w.setFixedWidth(410)
        left = QtWidgets.QVBoxLayout(left_w)
        left.setContentsMargins(0, 0, 0, 0)
        left.setSpacing(6)
        body.addWidget(left_w)

        # 모드: 수동(직접 조종) / 자동(스스로 주행)
        mode = QtWidgets.QHBoxLayout()
        self.btn_manual = self._button("수동 모드 · 직접 조종", "누르면 JETANK 가 멈추고, 방향 버튼으로 직접 움직입니다", "mode", 36)
        self.btn_auto = self._button("자동 모드 · 스스로 주행", "할 일을 고르고 '출발' 을 누르면 스스로 달립니다. 누르는 것만으로는 출발하지 않습니다", "mode", 36)
        grp = QtWidgets.QButtonGroup(self)
        for b in (self.btn_manual, self.btn_auto):
            b.setCheckable(True)
            grp.addButton(b)
            mode.addWidget(b)
        self.btn_manual.setChecked(True)
        self.btn_manual.clicked.connect(self.go_manual)
        self.btn_auto.clicked.connect(lambda: self.show_mode(True))
        left.addLayout(mode)
        self.pages = QtWidgets.QStackedWidget()
        self.pages.addWidget(self._manual_page())
        self.pages.addWidget(self._auto_page())
        left.addWidget(self.pages, 1)

        # 두 모드에서 함께 쓰는 준비 버튼
        prep = QtWidgets.QHBoxLayout()
        self.btn_home = self._button("팔 초기화 (주행 자세로)", "픽앤플레이스를 멈춘 뒤 팔을 원래 자리로 되돌립니다. 집게가 벌어지므로 들고 있던 큐브는 떨어질 수 있습니다", h=30)
        self.btn_home.clicked.connect(lambda: self.send_cmd("arm_home"))
        self.btn_cam = self._button("카메라 초기화", "카메라 화면이 안 나올 때 카메라를 껐다가 다시 켭니다. 주행은 멈춥니다", h=30)
        self.btn_cam.clicked.connect(lambda: self.send_cmd("camera_init"))
        prep.addWidget(self.btn_home, 3)
        prep.addWidget(self.btn_cam, 2)
        left.addLayout(prep)

        # 오른쪽: 화면과 기록
        right = QtWidgets.QVBoxLayout()
        right.setSpacing(6)
        body.addLayout(right, 1)
        tabs = self.tabs = QtWidgets.QTabWidget()
        self.lb_cam = QtWidgets.QLabel("카메라 화면을 기다리는 중")
        self.lb_cam.setAlignment(Qt.AlignCenter)
        self.lb_cam.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Ignored)
        self.log_view = QtWidgets.QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(1000)
        self.cols = ["time", "cpu_temp", "gpu_temp", "wifi_dbm", "battery_v", "cpu_load", "manual_mode", "last_cmd"]
        self.table = self._make_table(self.cols)
        self.cmd_cols = ["time", "cmd_string", "is_finish", "arg_string"]
        self.cmd_table = self._make_table(self.cmd_cols)
        sense = QtWidgets.QWidget()
        sl = QtWidgets.QVBoxLayout(sense)
        sl.setContentsMargins(4, 4, 4, 4)
        sl.addWidget(self.table)
        btn_save = self._button("지금까지 받은 센서 기록을 CSV 파일로 저장", h=28)
        btn_save.clicked.connect(lambda: self.save_records(show=True))
        sl.addWidget(btn_save)
        for w, name in ((self.lb_cam, "카메라"), (self.log_view, "로그"), (sense, "센서 기록"), (self.cmd_table, "보낸 명령"),
                        (self._advanced_page(), "고급 설정")):
            tabs.addTab(w, name)
        right.addWidget(tabs, 1)

        # 지금 하는 일과 집게 상태
        now = QtWidgets.QGridLayout()
        now.setHorizontalSpacing(8)
        now.addWidget(self._text("지금 하는 일", "h"), 0, 0)
        self.lb_now = self._text("JETANK 응답을 기다리는 중")
        self.lb_now.setStyleSheet("color:#1f2a3a;")
        self.lb_now.setMinimumHeight(34)
        now.addWidget(self.lb_now, 0, 1, 1, 3)
        now.addWidget(self._text("집게", "h"), 1, 0)
        self.lb_hold = QtWidgets.QLabel("집게 확인 전")
        now.addWidget(self.lb_hold, 1, 1)
        self.lb_done = self._text("담은 큐브: 없음", "h")
        now.addWidget(self.lb_done, 1, 2)
        now.setColumnStretch(3, 1)
        right.addWidget(self._card(now))

        self.lb_last = QtWidgets.QLabel("")       # 가장 최근 로그 한 줄
        self.lb_last.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Preferred)
        root.addWidget(self.lb_last)

        # 키보드: 방향은 수동 모드에서만, 스페이스는 언제나 정지
        for key, cmd in (("W", "go"), ("S", "back"), ("A", "left"), ("D", "right"), ("Space", "stop")):
            sc = QtGui.QShortcut(QtGui.QKeySequence(key), self) if hasattr(QtGui, "QShortcut") \
                else QtWidgets.QShortcut(QtGui.QKeySequence(key), self)
            sc.activated.connect(lambda cc=cmd: self.send_move(cc) if cc == "stop" or self.pages.currentIndex() == 0 else None)

        self.set_broker_state(False, "연결 중...")
        self.set_agv_state(False, "응답 없음")
        self.set_hold("집게 확인 전")
        self.refresh_auto()

    def _manual_page(self):
        page = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(page)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(6)
        grid = QtWidgets.QGridLayout()
        self.btns = {}
        for cmd, text, r, c in (("go", "▲ 전진 (W)", 0, 1), ("left", "◀ 좌회전 (A)", 1, 0), ("stop", "정지 (Space)", 1, 1),
                                ("right", "우회전 (D) ▶", 1, 2), ("back", "▼ 후진 (S)", 2, 1)):
            b = self._button(text, name="stop" if cmd == "stop" else "", h=52)
            b.clicked.connect(lambda _=False, cc=cmd: self.send_move(cc))
            grid.addWidget(b, r, c)
            self.btns[cmd] = b
        for c in range(3):
            grid.setColumnStretch(c, 1)
        v.addWidget(self._card(grid))
        g = QtWidgets.QGridLayout()
        g.addWidget(self._text("수동 속도", "h"), 0, 0)
        self.sl_speed = QtWidgets.QSlider(Qt.Horizontal)
        self.sl_speed.setRange(10, 100)
        self.sl_speed.setValue(40)
        self.lb_speed = QtWidgets.QLabel("0.40")
        self.sl_speed.valueChanged.connect(lambda x: self.lb_speed.setText("%.2f" % (x / 100.0)))
        g.addWidget(self.sl_speed, 0, 1)
        g.addWidget(self.lb_speed, 0, 2)
        g.addWidget(self._text("위 방향 버튼으로 움직일 때의 빠르기입니다. 자동 주행에는 영향이 없습니다."), 1, 0, 1, 3)
        g.addWidget(self._text("한 번에 움직이는 시간", "h"), 2, 0)
        self.sp_dur = self._spin(0.0, 10.0, 0.5, 1.0, 1, " 초")
        g.addWidget(self.sp_dur, 2, 1, 1, 2)
        g.addWidget(self._text("방향 버튼을 한 번 누르면 이 시간만큼 움직이고 스스로 멈춥니다. 0으로 두면 '정지' 를 누를 때까지 계속 움직입니다."), 3, 0, 1, 3)
        v.addWidget(self._card(g))
        v.addStretch(1)
        return page

    def _auto_page(self):
        page = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(page)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(6)

        # 세부 모드: 기본은 라인 트레이싱, 두 가지를 더 켤 수 있다
        g = QtWidgets.QGridLayout()
        g.addWidget(self._text("선 따라 주행(라인 트레이싱)이 기본입니다. 더 할 일을 고르세요.", "h"), 0, 0, 1, 2)
        self.ck_cone = QtWidgets.QCheckBox("트래픽콘 우회")
        self.ck_pick = QtWidgets.QCheckBox("픽앤플레이스")
        for i, (ck, tip) in enumerate(((self.ck_cone, "콘이 길을 막으면 사선 길로 돌아감"),
                                       (self.ck_pick, "큐브를 집어 같은 색 수거함에 넣음"))):
            ck.setObjectName("task")
            ck.setFocusPolicy(Qt.NoFocus)
            g.addWidget(ck, i + 1, 0)
            g.addWidget(self._text(tip), i + 1, 1)
        g.setColumnStretch(1, 1)
        self.lb_plan = QtWidgets.QLabel()
        self.lb_plan.setWordWrap(True)
        g.addWidget(self.lb_plan, 3, 0, 1, 2)
        v.addWidget(self._card(g))

        # 옮길 색과 순서 (픽앤플레이스를 켰을 때만 보인다)
        c = QtWidgets.QGridLayout()
        c.addWidget(self._text("옮길 색", "h"), 0, 0)
        self.order, self.bt_color = [k for k, _, _ in COLORS], {}
        for i, (key, text, col) in enumerate(COLORS):
            b = ColorButton(text, col)
            b.clicked.connect(lambda _=False, k=key: self.pick_color(k))
            c.addWidget(b, 0, i + 1)
            self.bt_color[key] = b
        c.addWidget(self._text("순서", "h"), 1, 0)
        self.rb_seen = QtWidgets.QRadioButton("먼저 보이는 큐브부터")
        self.rb_order = QtWidgets.QRadioButton("내가 누른 순서대로")
        self.rb_order.setToolTip("1번 색을 먼저 찾습니다. 다른 색은 보여도 지나치고, 한 바퀴를 돌아도 1번이 없으면 다음 번호로 넘어갑니다")
        self.rb_seen.setChecked(True)
        rr = QtWidgets.QHBoxLayout()
        for b in (self.rb_seen, self.rb_order):
            b.setFocusPolicy(Qt.NoFocus)
            rr.addWidget(b)
        rr.addStretch(1)
        c.addLayout(rr, 1, 1, 1, 3)
        self.rb_order.toggled.connect(self.order_mode)
        self.color_card = self._card(c)
        v.addWidget(self.color_card)

        # 속도와 조향
        s = QtWidgets.QGridLayout()
        self.sp_auto = self._spin(AUTO_RANGE[0], AUTO_RANGE[1], 0.01, 0.18)
        self.sp_gain = self._spin(0.02, 0.30, 0.01, 0.10)
        self.lb_range = self._text("")
        s.addWidget(self._text("자동 속도", "h"), 0, 0)
        s.addWidget(self.sp_auto, 0, 1)
        s.addWidget(self.lb_range, 0, 2)
        s.addWidget(self._text("조향 강도", "h"), 1, 0)
        s.addWidget(self.sp_gain, 1, 1)
        s.addWidget(self._text("클수록 모퉁이에서 급하게 꺾음"), 1, 2)
        s.setColumnStretch(2, 1)
        self.ck_link = QtWidgets.QCheckBox("속도를 바꾸면 조향 강도도 알맞게 함께 바꾸기")
        self.ck_link.setChecked(True)
        self.ck_link.setFocusPolicy(Qt.NoFocus)
        self.ck_link.setToolTip("켜면 하나를 바꿀 때 다른 하나도 함께 바뀝니다 (속도 0.18 이면 조향 0.10, 0.30 이면 0.15). 끄면 따로 바꿀 수 있고, 다시 켜면 그때 값을 기준으로 바뀝니다")
        s.addWidget(self.ck_link, 2, 0, 1, 3)
        v.addWidget(self._card(s))
        self.ratio = self.sp_gain.value() / self.sp_auto.value() ** LINK_POW

        v.addStretch(1)
        go = QtWidgets.QHBoxLayout()
        self.btn_go = self._button("출발", "고른 일을 시작합니다", "go", 42)
        self.btn_go.clicked.connect(self.start_auto)
        self.btn_stop = self._button("정지 (Space)", "바퀴와 팔을 바로 멈춥니다", "stop", 42)
        self.btn_stop.clicked.connect(lambda: self.send_move("stop"))
        go.addWidget(self.btn_go)
        go.addWidget(self.btn_stop)
        v.addLayout(go)

        self.tune_timer = QtCore.QTimer(self)
        self.tune_timer.setSingleShot(True)
        self.tune_timer.timeout.connect(self.apply_tuning)
        self.sp_auto.valueChanged.connect(lambda _: self.speed_changed(True))
        self.sp_gain.valueChanged.connect(lambda _: self.speed_changed(False))
        self.ck_link.toggled.connect(self.link_changed)
        self.ck_cone.toggled.connect(lambda _: (self.refresh_auto(), self.tune_timer.start(400)))
        self.ck_pick.toggled.connect(self.pick_toggled)
        return page

    def _advanced_page(self):
        page = QtWidgets.QWidget()
        g = QtWidgets.QGridLayout(page)
        g.addWidget(self._text("평소에는 바꿀 필요가 없습니다. 자동 모드에서만 쓰입니다.", "h"), 0, 0, 1, 3)
        self.sp_trim = self._spin(-0.40, 0.40, 0.05, 0.15)
        self.sp_trim.valueChanged.connect(lambda _: self.tune_timer.start(400))
        self.sp_pick = {"size": self._spin(1.5, 5.0, 0.5, 3.0, 1, " cm"), "dx": self._spin(-4.0, 4.0, 0.5, 0.0, 1, " cm"),
                        "dz": self._spin(-3.0, 4.0, 0.5, 0.0, 1, " cm")}
        for i, (name, sp, tip) in enumerate((
                ("좌우 치우침 보정", self.sp_trim, "직선에서 선의 왼쪽으로 치우쳐 달리면 올리고, 오른쪽으로 치우치면 내립니다."),
                ("큐브 크기", self.sp_pick["size"], "옮길 큐브의 한 변 길이입니다."),
                ("집는 위치 앞뒤", self.sp_pick["dx"], "집게가 큐브에 못 미치면 올리고, 지나치면 내립니다."),
                ("집는 높이", self.sp_pick["dz"], "집게가 바닥에 닿으면 올리고, 큐브 윗부분만 물면 내립니다.")), 1):
            g.addWidget(self._text(name, "h"), i, 0)
            g.addWidget(sp, i, 1)
            g.addWidget(self._text(tip), i, 2)
        g.setColumnStretch(2, 1)
        b = self.btn_reset = self._button("처음 값으로 되돌리기", h=28)
        b.clicked.connect(lambda: [sp.setValue(x) for sp, x in (
            (self.sp_trim, 0.15), (self.sp_pick["size"], 3.0), (self.sp_pick["dx"], 0.0), (self.sp_pick["dz"], 0.0))])
        g.addWidget(b, 5, 0, 1, 2)
        g.setRowStretch(6, 1)
        return page

    # ------------------------------------------------------------- 자동 모드 고르기
    def show_mode(self, auto):
        (self.btn_auto if auto else self.btn_manual).setChecked(True)
        self.pages.setCurrentIndex(int(auto))

    def go_manual(self):
        self.show_mode(False)
        self.send_cmd("mode_manual")

    def pick_color(self, key):
        if key in self.order:
            self.order.remove(key)
        else:
            self.order.append(key)
        self.refresh_auto()

    def order_mode(self, on):
        """순서 모드를 켜면 비워 두고 누르는 차례로 번호를 매긴다. 끄면 고른 색 그대로 (없으면 모두)"""
        self.order = [] if on else self.order or [k for k, _, _ in COLORS]
        self.refresh_auto()

    def pick_toggled(self, on):
        self.sp_auto.setRange(*(PICK_RANGE if on else AUTO_RANGE))
        self.refresh_auto()

    def link_changed(self, on):
        if on:
            self.ratio = self.sp_gain.value() / self.sp_auto.value() ** LINK_POW

    def speed_changed(self, by_speed):
        """연동: 하나를 바꾸면 다른 하나도 알맞게"""
        if self.ck_link.isChecked():
            for sp in (self.sp_auto, self.sp_gain):
                sp.blockSignals(True)
            if not by_speed:
                self.sp_auto.setValue((self.sp_gain.value() / self.ratio) ** (1 / LINK_POW))
            want = self.sp_auto.value() ** LINK_POW * self.ratio
            if by_speed or abs(self.sp_gain.value() - want) > 0.0101:      # 속도가 끝까지 갔으면 조향도 거기서 멈춘다
                self.sp_gain.setValue(want)
            for sp in (self.sp_auto, self.sp_gain):
                sp.blockSignals(False)
        self.refresh_auto()
        self.tune_timer.start(400)

    def refresh_auto(self):
        """고른 것에 맞춰 설명, 번호, 누를 수 있는 버튼을 바꾼다"""
        cone, pick, seq = self.ck_cone.isChecked(), self.ck_pick.isChecked(), self.rb_order.isChecked()
        names = dict((k, t) for k, t, _ in COLORS)
        for k, b in self.bt_color.items():
            b.set_mark("" if k not in self.order else str(self.order.index(k) + 1) if seq else "✓")
        self.color_card.setVisible(pick)
        top = 0.18 if cone and pick else 0.30        # 처음 써 볼 때 권하는 속도
        fast = self.sp_auto.value() > top + .001
        self.lb_range.setText("처음에는 %.2f 부터 시험해 보세요" % top if fast else
                              "큐브·수거함 앞에서는 0.20 으로 줄임" if pick else "클수록 빨리 달림 (%.2f~%.2f)" % AUTO_RANGE)
        self.lb_range.setStyleSheet("color:#b45309;" if fast else "")
        ok = True
        if cone and pick and not BOTH_READY:
            ok, txt = False, "두 가지를 함께 하는 주행은 준비 중입니다. 하나만 켜 주세요."
        elif pick and not self.order:
            ok, txt = False, "옮길 색을 먼저 할 순서대로 눌러 주세요." if seq else "옮길 색을 하나 이상 골라 주세요."
        elif pick:
            txt = ("→ 콘은 사선으로 피하면서 %s 큐브를 옮깁니다." if cone else "→ 선을 따라 달리며 %s 큐브를 옮깁니다.") % (" → ".join if seq else ", ".join)(
                names[k] for k in (self.order if seq else [c[0] for c in COLORS if c[0] in self.order]))
        else:
            txt = "→ 선을 따라 달리다가 콘이 막고 있으면 사선 길로 돌아갑니다." if cone else "→ 선만 따라 달립니다."
        self.lb_plan.setText(txt)
        self.lb_plan.setStyleSheet("font-weight:bold;color:%s;" % ("#1565c0" if ok else "#c62828"))
        if self.agv_ver is None or self.agv_ver < P.AGV_VER:
            ok = False
            self.lb_plan.setText("JETANK 연결을 기다리는 중이라 아직 출발할 수 없습니다." if self.agv_ver is None else
                                 "JETANK 에 새 프로그램을 올려야 출발할 수 있습니다.")
            self.lb_plan.setStyleSheet("font-weight:bold;color:#c62828;")
        run = self.auto_on or self.pick_on
        self.btn_go.setEnabled(ok and not run)
        self.btn_go.setText("하는 중" if run else "출발")
        self.ck_pick.setEnabled(not run)                      # 달리는 중에는 정지한 뒤에 바꾼다
        self.ck_cone.setEnabled(not self.pick_on)
        for w in [self.rb_seen, self.rb_order, self.btn_reset] + \
                list(self.bt_color.values()) + list(self.sp_pick.values()):
            w.setEnabled(not self.pick_on)

    def set_hold(self, hold):
        self.lb_hold.setText(hold)
        self.lb_hold.setStyleSheet("color:white;font-weight:bold;padding:2px 8px;border-radius:4px;background:%s;" % (
            "#2e7d32" if hold.startswith("큐브") else "#1565c0" if hold.startswith("빈") else "#757575"))

    # ------------------------------------------------------------- helpers
    def _make_table(self, cols):
        t = QtWidgets.QTableWidget(0, len(cols))
        t.setHorizontalHeaderLabels([COL_LABELS.get(c, c) for c in cols])
        t.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
        t.horizontalHeader().setSectionResizeMode(0, QtWidgets.QHeaderView.ResizeToContents)
        t.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        t.verticalHeader().setVisible(False)
        return t

    def _push_row(self, table, cols, d):
        """최신 데이터를 맨 위에 추가하고 MAX_ROWS 개만 유지"""
        table.insertRow(0)
        for i, k in enumerate(cols):
            v = d.get(k, "")
            if v is None:
                v = "-"
            elif isinstance(v, float):
                v = "%.2f" % v
            elif k == "time":
                v = str(v)[11:]          # 날짜는 생략하고 시:분:초.ms 만 표시
            item = QtWidgets.QTableWidgetItem(str(v))
            item.setTextAlignment(Qt.AlignCenter)
            table.setItem(0, i, item)
        while table.rowCount() > MAX_ROWS:
            table.removeRow(table.rowCount() - 1)

    def log(self, text, bad=False):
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
            self.log_file.write("%s %s\n" % (P.now_str()[:10], line))
            self.log_file.flush()
        except (IOError, OSError, ValueError):      # ValueError: 창을 닫는 중
            pass

    def set_broker_state(self, ok, text):
        color = "#2e7d32" if ok else "#c62828"
        self.lb_broker.setText("● 서버 %s" % text)
        self.lb_broker.setStyleSheet("color:%s;font-weight:bold;" % color)
        self.btn_conn.setText("연결 해제" if ok or self.mqtt.client else "연결")

    def set_agv_state(self, ok, text):
        color = "#2e7d32" if ok else "#ef6c00"
        self.lb_agv.setText("● JETANK %s" % text)
        self.lb_agv.setStyleSheet("color:%s;font-weight:bold;" % color)

    # ---------------------------------------------------------- connection
    def connect_broker(self):
        host = self.ed_host.text().strip()
        port = self.ed_port.value()
        self.log("Broker %s:%d 연결 시도" % (host, port))
        self.set_broker_state(False, "연결 중...")
        self.mqtt.start(host, port)
        self.btn_conn.setText("연결 해제")

    def toggle_connect(self):
        if self.mqtt.client is not None:
            self.mqtt.stop()
            self.set_broker_state(False, "연결 해제됨")
            self.btn_conn.setText("연결")
            self.log("Broker 연결 해제")
        else:
            self.connect_broker()

    def on_connected(self, ok, text):
        self.set_broker_state(ok, "연결됨" if ok else "끊김")
        self.log(text)

    def on_agv_status(self, text):
        self.log("JETANK 프로그램 %s" % {"online": "켜짐", "offline": "꺼짐"}.get(text, text), text == "offline")
        if text == "offline":
            self.set_agv_state(False, "오프라인")

    def on_event(self, payload):
        """JETANK 가 보낸 진행 기록 (콘 인식, 우회 결정, 큐브 집음, 수거함에 넣음 등)"""
        try:
            text = str(json.loads(payload.decode("utf-8"))["text"])
        except (ValueError, KeyError, TypeError):
            return
        self.log("[JETANK] %s" % text, any(w in text for w in ("오류", "못 ", "멈춤", "놓침", "끊")))

    def on_camera(self, jpg):
        pm = QtGui.QPixmap()
        if pm.loadFromData(jpg):
            self.last_cam = datetime.datetime.now()
            w = pm.width()
            pm = pm.scaled(self.lb_cam.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
            d = P.unpack_boxes(jpg)
            if d and not pm.isNull():
                try:
                    self.draw_boxes(pm, d, pm.width() / float(w))
                except Exception as e:
                    self.log("콘 상자 표시 오류(무시): %s" % e)
            self.lb_cam.setPixmap(pm)

    def draw_boxes(self, pm, d, k):
        """JETANK 가 판단에 쓴 콘 인식 결과를 그 화면 위에 그린다"""
        box = d.get("box")
        g = QtGui.QPainter(pm)
        try:
            f = QtGui.QFont(self.font())
            f.setPixelSize(max(12, pm.height() // 24))
            f.setBold(True)
            g.setFont(f)
            h = g.fontMetrics().height()

            used = []

            def label(x, y, text, color):
                w = g.fontMetrics().boundingRect(text).width() + 12
                x = max(0, min(int(x), pm.width() - w))
                y = int(y)
                while y > h + 8 and any(QtCore.QRect(x, y, w, h + 4).intersects(o) for o in used):
                    y -= 4                          # 앞뒤로 겹친 콘의 글자가 서로 가리지 않게 위로 올린다
                used.append(QtCore.QRect(x, y, w, h + 4))
                g.fillRect(used[-1], color)
                g.setPen(QtGui.QColor("white"))
                g.drawText(QtCore.QRect(x, int(y), w, h + 4), Qt.AlignCenter, text)

            if d.get("pick") is not None:
                for x, y, w, bh, color, dist, ok in d["pick"]:
                    c = QtGui.QColor("#1b5e20" if ok else "#757575")
                    g.setPen(QtGui.QPen(c, max(2, pm.height() // 150)))
                    g.setBrush(Qt.NoBrush)
                    g.drawRect(QtCore.QRectF(x * k, y * k, w * k, bh * k))
                    if ok:
                        name = {"red": "빨강", "green": "초록", "blue": "파랑"}.get(color, color)
                        label(x * k, max(h + 8, y * k - h - 6), "%s %.1fcm" % (name, dist), c)
                label(0, 0, d.get("state") or "집기", QtGui.QColor("#1b5e20"))
                return
            near = sorted(box or [], key=lambda b: -b[3])
            for x0, y0, x1, y1, p, block in near:
                c = QtGui.QColor("#d50000" if block else "#e65100")
                g.setPen(QtGui.QPen(c, max(2, pm.height() // 150)))
                g.setBrush(Qt.NoBrush)
                g.drawRect(QtCore.QRectF(x0 * k, y0 * k, (x1 - x0) * k, (y1 - y0) * k))
            for x0, y0, x1, y1, p, block in near:
                c = QtGui.QColor("#d50000" if block else "#e65100")
                label(x0 * k, max(h + 8, y0 * k - h - 6), "콘 %d%%%s" % (p, " 경로 막음" if block else ""), c)
            route = {"본선": "정상 경로 주행", "사선 경로": "사선 경로로 우회"}.get(d.get("route"), d.get("state") or "")
            n = "" if box is None else " | 콘 %d개 인식" % len(box) if box else " | 콘 없음"
            label(0, 0, route + n, QtGui.QColor("#1b5e20" if d.get("route") == "본선" else "#b71c1c"))
        finally:
            g.end()

    def on_db_status(self, ok, text):
        self.log("[DB] %s" % text)
        if not ok and not self.db.enabled:
            self.lb_db.setText("● DB: 꺼짐")
            self.lb_db.setStyleSheet("color:#888;font-weight:bold;")

    def check_agv_alive(self):
        if self.db.enabled:
            color = "#2e7d32" if self.db.fail_count == 0 else "#ef6c00"
            self.lb_db.setText("● DB: %d건%s" % (
                self.db.ok_count, "" if not self.db.fail_count else " (실패 %d)" % self.db.fail_count))
            self.lb_db.setStyleSheet("color:%s;font-weight:bold;" % color)
        if self.last_cam and (datetime.datetime.now() - self.last_cam).total_seconds() > AGV_TIMEOUT_SEC:
            self.last_cam = None         # 멈춘 화면을 실시간으로 착각하지 않게
            self.lb_cam.setText("카메라 화면 끊김")
        if self.last_rx is None:
            return
        gap = (datetime.datetime.now() - self.last_rx).total_seconds()
        if gap > AGV_TIMEOUT_SEC:
            self.set_agv_state(False, "응답 없음 (%.0f초)" % gap)
            self.lb_now.setText("JETANK 응답을 기다리는 중")
            if self.agv_ver is not None:
                self.auto_on, self.pick_on, self.agv_ver = False, False, None
                self.refresh_auto()

    # ------------------------------------------------------------- command
    def send_move(self, cmd):
        speed = self.sl_speed.value() / 100.0
        dur = self.sp_dur.value()
        arg = "" if cmd == "stop" else "speed=%.2f;duration=%.1f" % (speed, dur)
        self.send_cmd(cmd, arg, "" if cmd == "stop" else "%s (속도 %.2f, %s)" % (P.CMD_LABELS[cmd], speed, "%.1f초" % dur if dur else "정지할 때까지"))

    def auto_args(self):
        return "speed=%.2f;gain=%.2f;trim=%.2f;cone=%d" % (
            self.sp_auto.value(), self.sp_gain.value(), self.sp_trim.value(), self.ck_cone.isChecked())

    def start_auto(self):
        """'출발': 고른 할 일대로 자동 모드 시작"""
        arg, what = self.auto_args(), "트래픽콘 우회" if self.ck_cone.isChecked() else "선 따라 주행"
        if self.ck_pick.isChecked():
            seq = self.rb_order.isChecked()
            colors = self.order if seq else [k for k, _, _ in COLORS if k in self.order]
            arg += ";pick=1;prio=%d;colors=%s;" % (seq, ",".join(colors)) + ";".join(
                "%s=%.1f" % (k, s.value()) for k, s in self.sp_pick.items())
            what = ("트래픽콘 우회 + " if self.ck_cone.isChecked() else "") + "픽앤플레이스 (%s)" % (" → " if seq else ", ").join(t for c in colors for k, t, _ in COLORS if k == c)
        self.send_cmd("mode_auto", arg, "출발: %s, 속도 %.2f, 조향 강도 %.2f" % (what, self.sp_auto.value(), self.sp_gain.value()))

    def apply_tuning(self):
        if self.auto_on or self.pick_on:           # tune=1 은 값만 바꾼다. 멈춰 있으면 JETANK 가 출발하지 않고 거부한다
            self.send_cmd("mode_auto", self.auto_args() + ";tune=1", "주행 중 설정 변경: 속도 %.2f, 조향 강도 %.2f%s" % (
                self.sp_auto.value(), self.sp_gain.value(), "" if self.pick_on else ", 트래픽콘 우회 %s" % ("켬" if self.ck_cone.isChecked() else "끔")))

    def send_cmd(self, cmd, arg="", note=""):
        if cmd != "mode_auto":
            self.auto_on = False
        payload = P.make_command(cmd, arg)
        if self.mqtt.publish(P.TOPIC_COMMAND, payload):
            d = json.loads(payload)
            self.pending[d["time"]] = cmd
            self._push_row(self.cmd_table, self.cmd_cols, d)
            self.db.request_upload(CDB.COL_COMMAND, d)
            self.log("[버튼] %s" % (note or P.CMD_LABELS[cmd]))
        else:
            self.log("[버튼] %s 보내지 못함: 서버에 연결되지 않음" % P.CMD_LABELS[cmd], True)

    # ------------------------------------------------------------- sensing
    def on_sensing(self, payload):
        try:
            d = P.parse_sensing(payload)
        except P.ProtocolError as e:
            self.log("잘못된 sensingData 무시: %s" % e)
            return
        self.last_rx = datetime.datetime.now()
        self.set_agv_state(True, "연결됨")
        self.records.append(d)
        self.auto_on = not d.get("manual_mode") and str(d.get("ai_state")).startswith(("주행 중", "장애물 앞 정지", "갈림길 확인 중", "바로 앞에 콘", "사선", "두 길 모두 콘"))
        self.sensing_count += 1
        if self.sensing_count % self.sensing_every == 1 or self.sensing_every == 1:
            self.db.request_upload(CDB.COL_SENSING, d)
        self.pick_on = bool(d.get("pick_busy"))
        self.agv_ver = d.get("agv_ver") or 0
        if self.first_rx:                          # 화면을 다시 켰을 때 JETANK 가 자동 모드면 자동 화면으로
            self.first_rx = False
            if not d.get("manual_mode"):
                self.show_mode(True)
        self.refresh_auto()
        bv = d.get("battery_v")
        self.lb_batt.setText("배터리 %s" % ("%.1fV" % bv if bv else "-"))
        ps = d.get("pick_state") or ""
        hold, sep, rest = ps[1:].partition("] ") if ps.startswith("[") else ("집게 확인 전", "", "")
        rest, done = rest if sep else ps, "없음"
        if rest.startswith("(담음: ") and ") " in rest:
            done, rest = rest[5:].split(") ", 1)
        self.set_hold(hold)
        self.lb_done.setText("담은 큐브: %s" % done)
        ai = str(d.get("ai_state") or "")
        if self.pick_on:
            txt = rest
        elif d.get("manual_mode"):
            txt = "멈춰 있음 (%s)" % ("'출발' 을 누르면 시작" if self.pages.currentIndex() else "방향 버튼으로 움직이세요") if ai in ("", "준비 완료") else "멈춰 있음 (%s)" % ai
            if rest and ai in ("", "준비 완료"):
                txt += "\n마지막 결과: %s" % rest
        elif ai == "주행 중":
            txt = "사선 길로 우회하는 중" if d.get("ai_route") == "사선 경로" else "선을 따라 달리는 중"
            if d.get("ai_cones"):
                txt += ", 콘 %d개 확인" % len(d["ai_cones"].split())
        elif ai in ("준비 완료", "일시 정지"):
            txt = "자동 모드, 멈춰 있음" + (" (%s)" % rest if ai == "준비 완료" and rest else "")
        else:
            txt = "자동 모드: %s" % ai
        self.lb_now.setText(txt)
        self.lb_now.setToolTip("%s\n%s" % (ai, ps))

        # 명령 수행 확인
        ct = d.get("last_cmd_time")
        if ct in self.pending and d.get("is_finish"):
            self.log("[JETANK] %s 명령 받음. %s" % (
                P.CMD_LABELS.get(self.pending.pop(ct), ct), d.get("msg", "")))
        elif ct in self.pending and d.get("msg"):
            self.log("[JETANK] %s 할 수 없음: %s" % (P.CMD_LABELS.get(self.pending.pop(ct), ct), d["msg"]), True)

        self._push_row(self.table, self.cols, d)

    # ------------------------------------------------------------- F1604
    def save_records(self, show=False):
        if not self.records:
            return None
        if not os.path.isdir(LOG_DIR):
            os.makedirs(LOG_DIR)
        path = os.path.join(LOG_DIR, "sensing_%s.csv" % datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
        keys = ["time", "num1", "num2", "cpu_temp", "gpu_temp", "wifi_dbm", "wifi_link", "cpu_load", "mem_used",
                "battery_v", "is_finish", "manual_mode", "last_cmd", "last_cmd_time", "msg",
                "ai_state", "ai_route", "ai_block", "ai_steer", "ai_fps", "ai_gain", "ai_trim", "ai_cone",
                "ai_pose", "ai_err", "ai_cones", "pick_state", "pick_busy"]
        with open(path, "w", newline="", encoding="utf-8-sig") as f:
            w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
            w.writeheader()
            w.writerows(self.records)
        self.log("센싱 데이터 %d건 저장: %s" % (len(self.records), path))
        if show:
            QtWidgets.QMessageBox.information(self, "저장 완료", path)
        return path

    def closeEvent(self, event):
        try:
            self.mqtt.publish(P.TOPIC_COMMAND, P.make_command("stop"))  # 안전 정지
            self.save_records()
        finally:
            self.mqtt.stop()
            self.db.stop()
            if self.log_file:
                self.log_file.close()
        event.accept()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--broker", default=P.BROKER_HOST)
    ap.add_argument("--port", type=int, default=P.BROKER_PORT)
    ap.add_argument("--firebase-key", default=None, help="Firebase 서비스 계정 키(.json)")
    ap.add_argument("--no-db", action="store_true", help="Firestore 업로드 끄기 (GUI 를 여러 대 띄울 때 중복 방지)")
    ap.add_argument("--sensing-every", type=int, default=5, help="센싱 데이터 N개마다 1개 Firestore 업로드")
    args = ap.parse_args()

    app = QtWidgets.QApplication(sys.argv)
    app.setStyle("Fusion")
    # 한글 글꼴 지정 (Rpi5 기본 글꼴에는 한글이 없어 깨짐 방지)
    try:
        fams = QtGui.QFontDatabase.families()
    except TypeError:  # PySide2: 인스턴스 메서드
        fams = QtGui.QFontDatabase().families()
    for fam in ("Malgun Gothic", "NanumGothic", "Noto Sans CJK KR", "Noto Sans KR"):
        if fam in fams:
            app.setFont(QtGui.QFont(fam, 10))
            break
    w = RemoteController(args.broker, args.port, "-" if args.no_db else args.firebase_key, args.sensing_every)
    small = app.primaryScreen().availableGeometry().height() < 640      # Rpi5 1024x600 화면에서는 꽉 차게
    (w.showMaximized if small else w.show)()
    run = getattr(app, "exec", None) or app.exec_
    sys.exit(run())


if __name__ == "__main__":
    main()
