# -*- coding: utf-8 -*-
"""PJT16 AGV(JETANK) MQTT 클라이언트

JETANK JupyterLab 터미널에서:
    python3 agv_client.py --broker 172.20.10.7
노트북 셀에서:
    %run agv_client.py --broker 172.20.10.7
jetbot 라이브러리가 없는 PC에서는 자동으로 시뮬레이션 모드로 실행된다(--sim 강제).

동작
 - agv/command 구독 -> 이동 명령 수행 (수동 모드에서만, 'stop'은 항상 허용)
 - 1초마다 agv/sensing 발행 (time, num1, num2, is_finish, manual_mode ...)
 - mode_manual / mode_auto 로 모드 전환 (자동 모드 = GUI 이동 명령 무시, 카메라 AI 로 도로 주행 + 트래픽콘 회피)
   자동 모드에서 'stop' = 그 자리에서 정지(자동 모드 일시 정지), GUI 의 '출발' 을 누르면 다시 달림
 - Broker 연결 끊김 시 즉시 모터 정지 + 자동 재연결, 잘못된 명령은 무시하고 사유를 보고
"""
import os
import sys
import time
import random
import argparse
import threading

if (getattr(sys.stdout, "encoding", "") or "").lower().replace("-", "") != "utf8" and hasattr(sys.stdout, "buffer"):
    import io  # 도커 컨테이너(ASCII 로캘)에서도 한글 출력이 깨지지 않도록
    sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding="utf-8", line_buffering=True)
    sys.stderr = io.TextIOWrapper(sys.stderr.buffer, encoding="utf-8", line_buffering=True)

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else os.getcwd()
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "common"))


def ensure_paho():
    """pip 이 없는 JETANK 용: paho-mqtt 가 없으면 wheels/paho-mqtt-*.tar.gz 를 풀어서 사용"""
    try:
        import paho.mqtt.client  # noqa: F401
        return
    except ImportError:
        pass
    import glob
    import tarfile
    vendor = os.path.join(HERE, "_vendor")
    srcs = glob.glob(os.path.join(vendor, "paho-mqtt-*", "src"))
    if not srcs:
        tars = glob.glob(os.path.join(HERE, "wheels", "paho-mqtt-*.tar.gz")) + \
            glob.glob(os.path.join(HERE, "paho-mqtt-*.tar.gz"))
        if not tars:
            raise ImportError("paho-mqtt 없음: wheels/paho-mqtt-*.tar.gz 를 스크립트 옆에 두세요")
        with tarfile.open(tars[0]) as t:
            t.extractall(vendor)
        srcs = glob.glob(os.path.join(vendor, "paho-mqtt-*", "src"))
    sys.path.insert(0, srcs[0])
    print("[AGV] 내장 paho-mqtt 사용: %s" % srcs[0])


ensure_paho()
import protocol as P  # noqa: E402
from jetson_sensors import JetsonSensors  # noqa: E402
from auto_drive import AutoDriver, STEER_GAIN, STEER_TRIM  # noqa: E402

try:                       # 집기 모드(별도 파일). 없어도 주행은 그대로 된다
    from drive_pick import DrivePick
except ImportError as _e:
    DrivePick = None
    print("[AGV] 집기 모드 파일 없음: %s" % _e)

PUBLISH_PERIOD = 1.0
CAMERA_PERIOD = 0.5    # GUI 로 카메라 화면을 보내는 간격
BOX_PERIOD = 0.25      # 콘 인식 상자를 함께 보낼 때의 간격
CAMERA_SERVO_ID = 5    # 카메라 틸트 서보
CAMERA_ANGLE = -30     # 실물 사진을 찍을 때(DataCollection 노트북)와 같은 각도
LINK_TIMEOUT = 2.5     # 내가 보낸 센싱 데이터가 Broker 에서 이 시간 동안 안 돌아오면 통신 끊김으로 보고 정지


# ---------------------------------------------------------------- 구동부
class SimRobot(object):
    """jetbot 이 없을 때 쓰는 가짜 로봇 (출력만)"""
    def set_motors(self, left, right):
        print("[SIM] motors L=%.2f R=%.2f" % (left, right))

    def stop(self):
        self.set_motors(0.0, 0.0)


def import_robot(name="Robot"):
    """jetbot.Robot (또는 Camera) import.
    홈 폴더(~)에서 실행하면 ~/jetbot (git 저장소 폴더)가 빈 패키지로 먼저 잡혀
    'cannot import name Robot' 이 나므로, 그 경우 홈/현재 폴더를 빼고 다시 시도한다."""
    try:
        import jetbot
        return getattr(jetbot, name)
    except (ImportError, AttributeError) as first:
        err = first
    bad = set([HERE, os.getcwd(), os.path.expanduser("~")])
    saved = list(sys.path)
    for name in [m for m in sys.modules if m == "jetbot" or m.startswith("jetbot.")]:
        del sys.modules[name]
    sys.path = [p for p in sys.path if os.path.abspath(p or ".") not in bad]
    try:
        import jetbot
        return getattr(jetbot, name)
    except (ImportError, AttributeError) as e:
        raise ImportError("%s / 재시도: %s" % (err, e))
    finally:
        sys.path = saved


def make_robot(force_sim):
    if not force_sim:
        try:
            Robot = import_robot()
            import jetbot
            print("[AGV] jetbot.Robot 사용 (실제 모터): %s" % getattr(jetbot, "__file__", jetbot))
            return Robot(), False
        except Exception as e:
            print("[AGV] jetbot 로드 실패 -> 시뮬레이션 모드 (%s)" % e)
    return SimRobot(), True


def parse_args_string(arg):
    """'speed=0.40;duration=1.0' -> dict"""
    out = {}
    for part in (arg or "").split(";"):
        if "=" in part:
            k, v = part.split("=", 1)
            out[k.strip()] = v.strip()
    return out


MODEL_DIR = os.path.join(HERE, "models")


def drive_model():
    """주행 모델: 이 폴더의 drive_model.txt 에 적힌 파일 (없으면 road_real.pth)
    road_sim.pth  시뮬레이션에서 학습한 2단계 모델 (선 찾기 + 조향)
    road_real.pth 실물 사진 187장으로 학습한 모델"""
    try:
        with open(os.path.join(HERE, "drive_model.txt")) as f:
            p = os.path.join(MODEL_DIR, os.path.basename(f.read().strip()))
        if os.path.isfile(p):
            return p
        print("[AGV] drive_model.txt 의 모델이 없어 road_real.pth 사용: %s" % p)
    except (IOError, OSError):
        pass
    return os.path.join(MODEL_DIR, "road_real.pth")


DEFAULT_MODELS = {
    "main": drive_model(),
    "side": "",      # 샛길 모델 side_v1 은 시뮬 전용이라 끔 -> 막힘이면 정지
    "block": os.path.join(MODEL_DIR, "block_near.pth"),
    # 노란 갈림길에서 정상/사선 경로 고르기 (둘 다 있으면 막힘/샛길 모델 대신 사용)
    "cone": os.path.join(MODEL_DIR, "cone_real.pth"),
    "map": os.path.join(MODEL_DIR, "diag_map.npz"),
}


class Agv(object):
    def __init__(self, host, port, force_sim=False, models=None, no_auto=False, cam_angle=None):
        self.cam_angle = cam_angle
        self.host, self.port = host, port
        self.robot, self.sim = make_robot(force_sim)
        self.sensors = JetsonSensors()
        print("[AGV] 센서: %s" % self.sensors.describe())
        self.manual_mode = True
        self.lock = threading.Lock()
        self.stop_timer = None
        self.last_cmd = ""
        self.last_cmd_time = ""
        self.is_finish = 0
        self.msg = ""
        self.cam_msg = ""
        self.last_event = ("", 0.0)
        self.connected = False
        self.link_ok = False
        self.last_echo = 0.0

        self.auto = None
        self.pick = None             # 집어서 옮기기
        self.pick_cmd = ("", "")
        if not self.sim and not no_auto:
            self.auto = AutoDriver(self._auto_motors, self.safe_stop, models or DEFAULT_MODELS, import_robot)
            self.auto.set_tilt = self._camera_tilt
            self.auto.tell = self.event
            if DrivePick:
                self.pick = DrivePick(self._pick_image, self.safe_stop, self._pick_done, self.auto, self._auto_motors)
                self.pick.tell = self.event
                self._pick_reload()          # 지금 파일 시각 기억
            self.auto.start()       # 모델 로딩은 뒤에서 (수동 조작은 바로 가능)

        self.client = P.new_client("pjt16-agv-%d" % os.getpid())
        self.client.on_connect = self.on_connect
        self.client.on_disconnect = self.on_disconnect
        self.client.on_message = self.on_message
        self.client.will_set(P.TOPIC_STATUS, "offline", qos=1, retain=True)
        self.client.reconnect_delay_set(min_delay=1, max_delay=5)

    # ---------------------------------------------------------- motors
    def drive(self, cmd, speed, duration):
        s = max(0.0, min(1.0, speed))
        table = {
            "go": (s, s), "back": (-s, -s),
            "left": (-s * 0.7, s * 0.7), "right": (s * 0.7, -s * 0.7),
        }
        with self.lock:
            self._cancel_timer()
            if cmd == "stop":
                self.robot.stop()
                return
            l, r = table[cmd]
            self.robot.set_motors(l, r)
            if duration > 0:
                self.stop_timer = threading.Timer(duration, self.safe_stop)
                self.stop_timer.daemon = True
                self.stop_timer.start()

    def _camera_tilt(self):
        """카메라 서보를 학습 사진과 같은 각도로 (실패해도 주행 준비는 계속)"""
        if self.cam_angle is None:
            return
        try:
            from SCSCtrl import TTLServo
            TTLServo.servoAngleCtrl(CAMERA_SERVO_ID, self.cam_angle, 1, 100)
            time.sleep(1.0)
            self.cam_msg = ""
            print("[AGV] 카메라 각도 %d도" % self.cam_angle)
        except Exception as e:
            self.cam_msg = "카메라 각도 설정 실패"
            print("[AGV] 카메라 각도 설정 실패: %s: %s" % (type(e).__name__, e))

    def _camera_stream(self):
        """GUI 확인용 카메라 화면. 끊기거나 느려도 주행에는 영향 없음"""
        last, box = None, None
        while True:
            time.sleep(CAMERA_PERIOD if box is None else BOX_PERIOD)
            au = self.auto
            cam = au.camera
            img, box = getattr(cam, "value", None), None
            view = getattr(au.avoid, "view", None)      # (화면, 시각, 콘 상자): 주행이 판단에 쓴 바로 그 화면
            on = au.enabled and not au.paused and au.cone
            pv = self.pick.view if self.pick and self.pick.busy else None
            if on and view is not None and time.time() - view[1] < .5:
                img, box = view[0], view[2]
            if pv is not None and time.time() - pv[1] < 3:
                img, on = pv[0], False
            else:
                pv = None
            if img is None or img is last or not (self.connected and self.link_ok and self.auto.ready):
                continue
            last = img
            try:
                import cv2
                ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 60])
                if ok:
                    data = buf.tobytes()
                    if on:                              # JPEG 뒤에 붙임: 옛 GUI 는 이 부분을 무시하고 화면만 보여 준다
                        data += P.pack_boxes({"box": box, "route": au.route, "state": au.state})
                    if pv is not None:
                        data += P.pack_boxes({"pick": pv[2], "state": self.pick.state})
                    self.client.publish(P.TOPIC_CAMERA, data, qos=0)
            except Exception as e:
                print("[AGV] 카메라 화면 전송 중단: %s" % e)
                return

    def _pick_image(self):
        return getattr(self.auto.camera, "value", None) if self.auto.ready else None

    def _pick_done(self, ok, msg):
        self.report(self.pick_cmd[0], self.pick_cmd[1], int(ok), msg)

    def _pick_reload(self):
        """집기 파일이 바뀌었으면 프로그램을 다시 켜지 않고 새로 읽는다"""
        import importlib
        import pick_arm
        import pick_vision
        import pick_place
        import drive_pick
        mods = (pick_arm, pick_vision, pick_place, drive_pick)
        now = [os.path.getmtime(m.__file__) for m in mods]
        old, self.pick_mtime = getattr(self, "pick_mtime", None), now
        if old is None or old == now or self.pick.busy:
            return
        try:
            for m in mods:
                importlib.reload(m)
            new = drive_pick.DrivePick(self._pick_image, self.safe_stop, self._pick_done, self.auto, self._auto_motors)
            new.away, new.state, new.tell = self.pick.away, self.pick.state, self.event
            self.pick = new
            print("[PICK] 바뀐 집기 코드를 새로 읽음")
        except Exception as e:
            print("[PICK] 새 집기 코드 읽기 실패, 이전 코드 사용: %s" % e)

    def _pick_command(self, cmd, t, args):
        """집어서 옮기기 / 팔 초기화. 바퀴는 멈추고 수동 모드에서만"""
        if self.pick is None or not self.auto.ready:
            self.report(cmd, t, 0, "집기 불가 (%s)" % ("집기 모드 파일 없음" if self.pick is None else "카메라 준비 안 됨"))
            return
        tour = cmd == "mode_auto"        # 자동 모드의 픽앤플레이스
        if not tour and self.auto.enabled and not self.auto.paused and not self.pick.busy:
            self.report(cmd, t, 0, "자동 주행 중에는 사용 불가, 정지를 먼저 누르세요")
            return
        if cmd == "pick_place" and not self.manual_mode:
            self.report(cmd, t, 0, "제자리 집기는 수동 모드에서만 됩니다")
            return
        try:
            v = [float(args.get(k, d)) for k, d in (("size", 3.0), ("dx", 0.0), ("dz", 0.0), ("speed", 0.18), ("gain", STEER_GAIN), ("trim", STEER_TRIM))]
        except ValueError:
            self.report(cmd, t, 0, "arg_string 값 오류")
            return
        if self.auto.enabled and not self.pick.busy:
            self.auto.disable()
        self.safe_stop()
        self._pick_reload()
        old, self.pick_cmd = self.pick_cmd, (cmd, t)
        why = self.pick.home() if cmd == "arm_home" else \
            self.pick.start_drive(v[0] / 100, v[1] / 100, v[2] / 100, *(v[3:] + [args.get("colors", ""), args.get("prio", "0") == "1"])) if tour or cmd == "drive_pick" else \
            self.pick.start(v[0] / 100, v[1] / 100, v[2] / 100, args.get("aim", "1") != "0")
        if why:
            self.pick_cmd = old
        elif tour:
            self.manual_mode = False
        self.report(cmd, t, 0 if why else 1, why or "%s 시작" % ("자동 모드: 픽앤플레이스" if tour else P.CMD_LABELS[cmd]))

    def _auto_motors(self, left, right):
        with self.lock:
            self._cancel_timer()
            self.robot.set_motors(left, right)

    def _cancel_timer(self):
        if self.stop_timer is not None:
            self.stop_timer.cancel()
            self.stop_timer = None

    def safe_stop(self):
        with self.lock:
            self._cancel_timer()
            try:
                self.robot.stop()
            except Exception as e:
                print("[AGV] 정지 실패: %s" % e)

    # ---------------------------------------------------------- mqtt
    def on_connect(self, client, userdata, flags, rc, properties=None):
        if P.rc_failed(rc):
            print("[AGV] Broker 연결 거부: %s" % rc)
            return
        self.connected = True      # 자동 주행 재개는 센싱 데이터가 실제로 돌아온 뒤 (_link_echo)
        client.subscribe([(P.TOPIC_COMMAND, 1), (P.TOPIC_CLOCK, 0), (P.TOPIC_SENSING, 0)])
        client.publish(P.TOPIC_STATUS, "online", qos=1, retain=True)
        print("[AGV] Broker %s:%d 연결 성공, '%s' 구독" % (self.host, self.port, P.TOPIC_COMMAND))

    def on_disconnect(self, client, userdata, *args):
        self.connected = False
        self.link_ok = False
        if self.pick:
            self.pick.stop()
        if self.auto:
            self.auto.pause("Broker 연결 끊김")
        self.safe_stop()   # 통신이 끊기면 즉시 정지 (fail-safe)
        print("[AGV] Broker 연결 끊김 -> 모터 정지, 재연결 시도")

    def _link_echo(self):
        """Broker 에서 내 센싱 데이터가 돌아옴 = 통신 정상"""
        self.last_echo = time.monotonic()
        if not self.link_ok:
            self.link_ok = True
            if self.auto:
                self.auto.resume()

    def _link_watch(self):
        """Wi-Fi 가 조용히 끊기면 MQTT 는 10~20초 뒤에야 알아채므로, 그 전에 스스로 정지"""
        while True:
            time.sleep(0.2)
            if self.link_ok and time.monotonic() - self.last_echo > LINK_TIMEOUT:
                self.link_ok = False
                if self.pick:
                    self.pick.stop()
                if self.auto:
                    self.auto.pause("통신 응답 없음")
                self.safe_stop()
                print("[AGV] %.1f초 동안 통신 응답 없음 -> 모터 정지" % LINK_TIMEOUT)

    def on_message(self, client, userdata, msg):
        if msg.topic == P.TOPIC_SENSING:
            self._link_echo()
            return
        if msg.topic == P.TOPIC_CLOCK:
            off = P.sync_clock_from_str(msg.payload.decode("utf-8", "replace"), tolerance=30)  # 느린 Wi-Fi 지연으로 시간이 앞뒤로 흔들리지 않게
            if off is not None:
                print("[AGV] GUI 기준 시간으로 시계 보정: %+.1f초" % off)
            return
        try:
            data = P.parse_command(msg.payload)
        except P.ProtocolError as e:
            print("[AGV] 잘못된 명령 무시: %s | %r" % (e, msg.payload[:100]))
            self.report("", "", 0, "invalid: %s" % e)
            return

        cmd = data["cmd_string"]
        t = data["time"]
        print("[AGV] 수신 %s (%s) arg=%s" % (cmd, t, data["arg_string"]))

        args = parse_args_string(data["arg_string"])
        if cmd in ("pick_place", "drive_pick", "arm_home"):
            self._pick_command(cmd, t, args)
            return
        if self.pick and self.pick.busy:
            if cmd in ("stop", "mode_manual"):
                self.pick.stop()         # 팔을 그 자리에 멈춘다 (아래에서 바퀴도 정지)
                self.auto.disable()
            elif cmd != "mode_auto" or args.get("tune", "0") != "1":
                self.report(cmd, t, 0, "집는 중에는 사용 불가, 정지를 먼저 누르세요")
                return
        elif self.pick and self.pick.away and (cmd == "camera_init" or cmd == "mode_auto" and args.get("pick", "0") != "1"):
            self.report(cmd, t, 0, "팔이 주행 자세가 아님, '팔 초기화' 를 먼저 누르세요")
            return
        if cmd == "mode_manual":
            self.manual_mode = True
            if self.auto:
                self.auto.disable()
            self.safe_stop()
            self.report(cmd, t, 1, "수동 모드 전환")
            return
        if cmd == "camera_init":
            self.manual_mode = True      # 초기화가 끝나도 스스로 출발하지 않게 수동 모드로
            self.safe_stop()
            why = "카메라 없음 (시뮬레이션 모드 또는 --no-auto)" if self.auto is None else \
                self.auto.reinit_camera(lambda ok, m: self.report(cmd, t, int(ok), m))
            if why:
                self.report(cmd, t, 0, why)
            return
        if cmd == "mode_auto":
            self.safe_stop()
            if self.auto is None:
                self.report(cmd, t, 0, "자동 주행 불가 (시뮬레이션 모드 또는 --no-auto)")
                return
            if self.auto.cam_req.is_set():
                self.report(cmd, t, 0, "카메라 초기화 중, 끝난 뒤 다시 누르세요")
                return
            if self.auto.error:
                self.report(cmd, t, 0, "자동 주행 불가: %s" % self.auto.error)
                return
            if args.get("tune", "0") == "1":        # 달리는 중에 속도와 조향만 바꾸기. 멈춰 있으면 출발하지 않는다
                try:
                    v = [float(args[k]) for k in ("speed", "gain", "trim")]
                except (KeyError, ValueError):
                    self.report(cmd, t, 0, "arg_string 값 오류")
                    return
                if self.pick is not None and self.pick.busy and self.pick.driving:
                    self.pick.tune(*v)
                    v[0] = self.pick.run[0]
                elif self.auto.enabled and not self.auto.paused and not self.manual_mode:
                    self.auto.tune(*(v + [args.get("cone", "0") == "1"]))
                    v[0] = self.auto.speed
                else:
                    self.report(cmd, t, 0, "달리는 중이 아니라서 다음 출발부터 적용")
                    return
                self.report(cmd, t, 1, "속도 %.2f, 조향 %.2f 로 바꿈" % (v[0], v[1]))
                return
            if args.get("pick", "0") == "1":
                if args.get("cone", "0") == "1":
                    self.report(cmd, t, 0, "트래픽콘 우회와 픽앤플레이스를 같이 하는 주행은 준비 중")
                else:
                    self._pick_command(cmd, t, args)
                return
            try:
                spd = float(args.get("speed", 0.18))
                gain = float(args.get("gain", STEER_GAIN))
                trim = float(args.get("trim", STEER_TRIM))
            except ValueError:
                spd, gain, trim = 0.18, STEER_GAIN, STEER_TRIM
            self.manual_mode = False
            self.auto.enable(spd, gain, args.get("cone", "0") == "1", trim)
            self.report(cmd, t, 1, "자동 모드 전환 (속도 %.2f, 조향 %.2f, 좌우 보정 %+.2f, 사선 우회 %s%s)" % (
                self.auto.speed, self.auto.gain, self.auto.trim, "켬" if self.auto.cone else "끔", "" if self.auto.ready else ", AI 모델 로딩이 끝나면 출발"))
            return

        if cmd == "stop" and not self.manual_mode:
            if self.auto:
                self.auto.pause("GUI 정지 명령", by_user=True)
            self.safe_stop()
            self.report(cmd, t, 1, "정지함 ('출발' 을 누르면 다시 달림)")
            return
        if cmd != "stop" and not self.manual_mode:
            self.report(cmd, t, 0, "자동 모드에서는 이동 명령 무시")
            return

        try:
            speed = float(args.get("speed", 0.4))
            duration = float(args.get("duration", 1.0))
        except ValueError:
            self.report(cmd, t, 0, "arg_string 값 오류")
            return
        try:
            self.drive(cmd, speed, duration)
            self.report(cmd, t, 1, "")
        except Exception as e:
            self.safe_stop()
            self.report(cmd, t, 0, "구동 오류: %s" % e)

    def event(self, text):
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
        self.last_cmd, self.last_cmd_time = cmd, cmd_time
        self.is_finish, self.msg = finished, msg
        self.publish_sensing()

    def publish_sensing(self):
        r = self.sensors.read()
        r["agv_ver"] = P.AGV_VER
        if self.sim:   # PC 시뮬레이션: 보드 센서가 없으면 그럴듯한 가짜 값
            r["cpu_temp"] = r.get("cpu_temp") or round(random.uniform(38, 48), 1)
            r["wifi_dbm"] = r.get("wifi_dbm") or round(random.uniform(-70, -50), 1)
        if self.auto:
            r.update(self.auto.status())
            if self.cam_msg:
                r["ai_state"] = "%s (%s)" % (r.get("ai_state", ""), self.cam_msg)
        if self.pick:
            r["pick_state"], r["pick_busy"] = self.pick.state, int(self.pick.busy)
        payload = P.make_sensing(
            num1=r.get("cpu_temp"),        # 실제 센서 1: CPU 온도(℃)
            num2=r.get("wifi_dbm"),        # 실제 센서 2: Wi-Fi 신호(dBm)
            extra=r,
            is_finish=self.is_finish,
            manual_mode=self.manual_mode,
            last_cmd=self.last_cmd,
            last_cmd_time=self.last_cmd_time,
            msg=self.msg,
        )
        if self.connected:
            self.client.publish(P.TOPIC_SENSING, payload, qos=0)

    # ---------------------------------------------------------- auto
    def auto_step(self):
        """자동 주행은 AutoDriver 스레드가 카메라 프레임마다 처리한다 (여기서는 할 일 없음)."""
        pass

    # ---------------------------------------------------------- main loop
    def run(self):
        off = P.sync_clock_from_http()
        if off is None:
            print("[AGV] 시계 보정 실패 (인터넷 없음) -> 장비 시계 그대로 사용")
        elif abs(off) > 1:
            print("[AGV] 장비 시계가 %+.0f초 틀려서 데이터 시간에 보정 적용" % off)
        while True:
            try:
                self.client.connect(self.host, self.port, keepalive=P.KEEPALIVE)
                break
            except Exception as e:
                print("[AGV] Broker 연결 실패(%s), 3초 후 재시도" % e)
                time.sleep(3)
        self.client.loop_start()
        w = threading.Thread(target=self._link_watch)
        w.daemon = True
        w.start()
        if self.auto:
            v = threading.Thread(target=self._camera_stream)
            v.daemon = True
            v.start()
        try:
            while True:
                if not self.manual_mode:
                    self.auto_step()
                self.publish_sensing()
                time.sleep(PUBLISH_PERIOD)
        except KeyboardInterrupt:
            print("[AGV] 종료")
        finally:
            if self.auto:
                self.auto.close()
            self.safe_stop()
            try:
                self.client.publish(P.TOPIC_STATUS, "offline", qos=1, retain=True).wait_for_publish(1)
            except Exception:
                pass
            self.client.disconnect()
            self.client.loop_stop()


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--broker", default=P.BROKER_HOST)
    ap.add_argument("--port", type=int, default=P.BROKER_PORT)
    ap.add_argument("--sim", action="store_true", help="모터 없이 시뮬레이션")
    ap.add_argument("--no-auto", action="store_true", help="자동 주행(카메라 AI) 끄기")
    ap.add_argument("--main-model", default=DEFAULT_MODELS["main"], help="직진(도로 주행) 모델")
    ap.add_argument("--side-model", default=DEFAULT_MODELS["side"], help="샛길 모델 ('' = 막힘이면 정지)")
    ap.add_argument("--block-model", default=DEFAULT_MODELS["block"], help="막힘 감지 모델 (resnet18 또는 JetBot AlexNet)")
    ap.add_argument("--cam-angle", type=int, default=CAMERA_ANGLE, help="카메라 서보 각도(도)")
    ap.add_argument("--no-cam-tilt", action="store_true", help="카메라 각도를 건드리지 않음")
    args = ap.parse_args(argv)
    models = {"main": args.main_model, "side": args.side_model or None, "block": args.block_model or None,
              "cone": DEFAULT_MODELS["cone"], "map": DEFAULT_MODELS["map"]}
    Agv(args.broker, args.port, args.sim, models, args.no_auto,
        None if args.no_cam_tilt else args.cam_angle).run()


if __name__ == "__main__":
    main()
