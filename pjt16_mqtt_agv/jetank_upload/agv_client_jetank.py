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

try:                       # 집기 모드(별도 파일). 없어도 주행은 그대로 된다
    from drive_pick import DrivePick
except ImportError as _e:
    DrivePick = None
    print("[AGV] 집기 모드 파일 없음: %s" % _e)

# ---- protocol (common/protocol.py 내장) ----
import json
import datetime

try:
    import pytz
    KST = pytz.timezone("Asia/Seoul")
except ImportError:  # pytz가 없으면 고정 오프셋으로 대체
    KST = datetime.timezone(datetime.timedelta(hours=9))

BROKER_HOST = "172.20.10.7"   # Raspberry Pi5 (mosquitto)
BROKER_PORT = 1883
KEEPALIVE = 10

AGV_VER = 4                    # JETANK 프로그램 판 번호. GUI 는 이보다 낮으면 자동 출발을 막는다
TOPIC_COMMAND = "agv/command"
TOPIC_SENSING = "agv/sensing"
TOPIC_STATUS = "agv/status"     # AGV online/offline (LWT)
TOPIC_CAMERA = "agv/camera"     # AGV 카메라 화면 (JPEG, 약 2fps)
TOPIC_EVENT = "agv/event"       # AGV 가 지금 한 일 (콘 인식, 우회 결정, 큐브 집음 등) -> GUI 로그
TOPIC_CLOCK = "agv/clock"       # GUI(Rpi5) -> AGV 기준 시간 (AGV 시계 보정용)

# 이동 명령
MOVE_CMDS = ("go", "back", "left", "right", "stop")
# 모드 명령
MODE_CMDS = ("mode_manual", "mode_auto")
# 장치 명령
DEVICE_CMDS = ("camera_init", "pick_place", "drive_pick", "arm_home")
ALL_CMDS = MOVE_CMDS + MODE_CMDS + DEVICE_CMDS

CMD_LABELS = {
    "go": "전진", "back": "후진", "left": "좌회전", "right": "우회전",
    "stop": "정지", "mode_manual": "수동 모드", "mode_auto": "자동 모드",
    "camera_init": "카메라 초기화", "pick_place": "집어서 옮기기", "drive_pick": "달리며 옮기기", "arm_home": "팔 초기화",
}


CLOCK_OFFSET = datetime.timedelta(0)   # 장비 시계 보정값 (sync_clock_from_http 로 설정)


def now_str():
    """한국 표준시(Asia/Seoul) 현재 시간 문자열 (ms 단위)"""
    return (datetime.datetime.now(KST) + CLOCK_OFFSET).strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]


def sync_clock_from_str(ref_time_str, tolerance=1.0):
    """GUI 가 보낸 기준 시간 문자열로 now_str() 보정. 반환: 보정 초(차이가 tolerance 이하면 None)"""
    global CLOCK_OFFSET
    try:
        ref = KST.localize(datetime.datetime.strptime(ref_time_str, "%Y-%m-%d %H:%M:%S.%f")) \
            if hasattr(KST, "localize") else \
            datetime.datetime.strptime(ref_time_str, "%Y-%m-%d %H:%M:%S.%f").replace(tzinfo=KST)
    except (ValueError, TypeError):
        return None
    diff = ref - datetime.datetime.now(KST)
    if abs((diff - CLOCK_OFFSET).total_seconds()) <= tolerance:
        return None
    CLOCK_OFFSET = diff
    return diff.total_seconds()


def sync_clock_from_http(url="https://www.google.com", timeout=5):
    """NTP 가 막힌 망에서 시계가 틀린 장비(JETANK 등)용.
    웹 서버 응답의 Date 헤더로 시계 차이를 구해 now_str() 에만 반영한다 (시스템 시계는 그대로, sudo 불필요).
    반환: 보정한 초(float), 실패 시 None"""
    global CLOCK_OFFSET
    try:
        try:
            from urllib.request import Request, urlopen
        except ImportError:
            return None
        from email.utils import parsedate_to_datetime
        resp = urlopen(Request(url, method="HEAD"), timeout=timeout)
        server = parsedate_to_datetime(resp.headers["Date"])
        CLOCK_OFFSET = server - datetime.datetime.now(datetime.timezone.utc)
        return CLOCK_OFFSET.total_seconds()
    except Exception:
        return None


def make_command(cmd_string, arg_string=""):
    """commandData(JSON 문자열) 생성"""
    return json.dumps({
        "time": now_str(),
        "cmd_string": cmd_string,
        "is_finish": 0,
        "arg_string": str(arg_string),
    }, ensure_ascii=False)


def make_event(text):
    """진행 기록(JSON 문자열) 생성"""
    return json.dumps({"time": now_str(), "text": text}, ensure_ascii=False)


def make_sensing(num1, num2, is_finish, manual_mode, last_cmd="", last_cmd_time="", msg="", extra=None):
    """sensingData(JSON 문자열) 생성
    num1 = CPU 온도(℃), num2 = Wi-Fi 신호(dBm). extra 에는 실제 센서 값 전체(cpu_temp, gpu_temp, wifi_dbm,
    wifi_link, cpu_load, mem_used, battery_v)를 담는다."""
    d = {
        "time": now_str(),
        "num1": num1,
        "num2": num2,
        "is_finish": int(is_finish),
        "manual_mode": int(manual_mode),
        "last_cmd": last_cmd,
        "last_cmd_time": last_cmd_time,
        "msg": msg,
    }
    if extra:
        d.update(extra)
    return json.dumps(d, ensure_ascii=False)


class ProtocolError(ValueError):
    pass


def parse_command(payload):
    """commandData 파싱 + 형식 검증. 잘못되면 ProtocolError"""
    try:
        data = json.loads(payload.decode("utf-8") if isinstance(payload, bytes) else payload)
    except (ValueError, UnicodeDecodeError) as e:
        raise ProtocolError("JSON 형식 오류: %s" % e)
    if not isinstance(data, dict):
        raise ProtocolError("JSON 객체가 아님")
    for key in ("time", "cmd_string"):
        if key not in data:
            raise ProtocolError("필수 항목 누락: %s" % key)
    if data["cmd_string"] not in ALL_CMDS:
        raise ProtocolError("알 수 없는 명령: %s" % data["cmd_string"])
    data.setdefault("is_finish", 0)
    data.setdefault("arg_string", "")
    return data


def parse_sensing(payload):
    """sensingData 파싱 + 형식 검증. 잘못되면 ProtocolError"""
    try:
        data = json.loads(payload.decode("utf-8") if isinstance(payload, bytes) else payload)
    except (ValueError, UnicodeDecodeError) as e:
        raise ProtocolError("JSON 형식 오류: %s" % e)
    if not isinstance(data, dict):
        raise ProtocolError("JSON 객체가 아님")
    for key in ("time", "num1", "num2", "is_finish", "manual_mode"):
        if key not in data:
            raise ProtocolError("필수 항목 누락: %s" % key)
    return data


def new_client(client_id):
    """paho-mqtt 1.x(JETANK) / 2.x(PC, Pi5) 모두 지원하는 Client 생성"""
    import paho.mqtt.client as mqtt
    try:
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
    except AttributeError:
        return mqtt.Client(client_id=client_id)


def rc_failed(rc):
    """paho 1.x(int) / 2.x(ReasonCode) 결과 코드 실패 여부"""
    if hasattr(rc, "is_failure"):
        return rc.is_failure
    return rc != 0


BOX_MARK = b"\n#BOX#"


def pack_boxes(d):
    """카메라 JPEG 뒤에 붙일 콘 인식 결과"""
    return BOX_MARK + json.dumps(d, ensure_ascii=False).encode("utf-8")


def unpack_boxes(data):
    """카메라 payload 에서 콘 인식 결과. 없거나 깨졌으면 None"""
    i = data.rfind(BOX_MARK)
    if i < 0:
        return None
    try:
        d = json.loads(data[i + len(BOX_MARK):].decode("utf-8"))
        return d if isinstance(d, dict) else None
    except ValueError:
        return None

import types
P = types.SimpleNamespace(**{k: v for k, v in dict(globals()).items() if not k.startswith("__")})

# ---- jetson_sensors.py 내장 ----
import os
import glob

INA219_ADDR = 0x41


def _read(path):
    with open(path) as f:
        return f.read()


class JetsonSensors(object):
    def __init__(self):
        self.zones = {}
        for z in glob.glob("/sys/devices/virtual/thermal/thermal_zone*"):
            try:
                self.zones[_read(os.path.join(z, "type")).strip()] = os.path.join(z, "temp")
            except Exception:
                pass
        self._prev_cpu = None
        self.bus = None
        try:
            import smbus
            self.bus = smbus.SMBus(1)
            self.bus.read_byte(INA219_ADDR)      # 칩이 있는지 확인
        except Exception:
            self.bus = None

    def describe(self):
        return "온도센서 %s, INA219 %s" % (sorted(self.zones) or "없음", "있음" if self.bus else "없음")

    # ---------------------------------------------------------------- 개별 센서
    def temp(self, name):
        p = self.zones.get(name)
        if not p:
            return None
        return round(int(_read(p).strip()) / 1000.0, 1)

    @staticmethod
    def wifi():
        # Inter-| sta-|   Quality        |   Discarded packets
        #  face | tus | link level noise |  nwid  crypt   frag  retry   misc | beacon | 22
        # wlan0: 0000   54.  -56.  -256        0      0      0      0     88        0
        for line in _read("/proc/net/wireless").splitlines()[2:]:
            parts = line.split()
            if len(parts) >= 4:
                link = float(parts[2].rstrip("."))
                level = float(parts[3].rstrip("."))
                return round(level, 1), round(min(100.0, link / 70.0 * 100.0), 1)
        return None, None

    def cpu_load(self):
        vals = [int(v) for v in _read("/proc/stat").splitlines()[0].split()[1:]]
        idle, total = vals[3] + vals[4], sum(vals)
        prev, self._prev_cpu = self._prev_cpu, (idle, total)
        if not prev or total == prev[1]:
            return None
        return round(100.0 * (1 - float(idle - prev[0]) / (total - prev[1])), 1)

    @staticmethod
    def mem_used():
        info = {}
        for line in _read("/proc/meminfo").splitlines():
            k, v = line.split(":", 1)
            info[k] = int(v.split()[0])
        return round(100.0 * (1 - float(info["MemAvailable"]) / info["MemTotal"]), 1)

    def battery_v(self):
        if not self.bus:
            return None
        raw = self.bus.read_word_data(INA219_ADDR, 0x02)    # Bus Voltage 레지스터
        raw = ((raw & 0xFF) << 8) | (raw >> 8)               # 빅엔디언으로 변환
        return round((raw >> 3) * 0.004, 2)                  # LSB 4mV

    # ---------------------------------------------------------------- 한 번에
    def read(self):
        out = {}

        def put(key, fn):
            try:
                out[key] = fn()
            except Exception:
                out[key] = None
        put("cpu_temp", lambda: self.temp("CPU-therm"))
        put("gpu_temp", lambda: self.temp("GPU-therm"))
        try:
            out["wifi_dbm"], out["wifi_link"] = self.wifi()
        except Exception:
            out["wifi_dbm"], out["wifi_link"] = None, None
        put("cpu_load", self.cpu_load)
        put("mem_used", self.mem_used)
        put("battery_v", self.battery_v)
        return out



# ---- cone_avoid.py 내장 ----
import math
import time

CAM_FWD = 0.085                # 실제로 도는 중심 -> 카메라
FRONT = CAM_FWD + 0.08         # 도는 중심 -> 집게 끝
TRACK = CAM_FWD - 0.02         # 도는 중심 -> 바퀴 앞끝
REAR = 0.22 - CAM_FWD          # 도는 중심 -> 차체 뒤끝
HALF_W = 0.0925                # 차체 반폭
GRIP_W = 0.062                 # 집게 반폭
CONE_R = 0.018                 # 콘 받침 반폭
CONE_MARGIN = 0.022            # 콘과 남겨 둘 간격
K_W, V_K = 1.5, 0.15           # 회전(rad/s) = K_W * 조향, 전진(매트/s) = V_K * 속도
LOOK = 0.12                    # 앞을 보는 거리
IN_MAX, OUT_MAX = 0.26, 0.18   # 안쪽(왼쪽) / 바깥쪽(오른쪽)으로 비킬 수 있는 최대 거리
LOST_ERR = 0.45                # 화면과 도면이 이보다 안 맞으면 위치를 모르는 것으로 봄
LOST_STOP_SEC = 0.5
DOUBT_ERR = 0.36               # 이보다 크면 근처를 다시 찾아 더 맞는 위치가 있는지 확인
MIN_MAT = 0.45                 # 화면에 매트가 이만큼은 보여야 처음 위치를 정함
CONE_TH = 0.35
PLAN_AT = 0.45                 # 콘이 이 거리(코스를 따라) 안에 들어오면 비키기 시작
MAX_BACK = 3                   # 물러나기 최대 횟수
CONE_TOP = 56                  # 신경망 입력에서 잘라 내는 윗부분


def _np():
    import numpy
    return numpy


def cam_rays(cam, u, v):
    """화면 좌표 -> 카메라 바로 아래 바닥에서 (앞, 오른쪽) 거리"""
    np = _np()
    fx, fy, cx, cy, p, r, h, k = cam
    a = (u - cx) / fx
    b = (v - cy) / fy
    q = np.sqrt(a * a + b * b + 1e-9)
    th = q * (1 + k * q * q)
    X = np.sin(th) * a / q
    Y = np.sin(th) * b / q
    Z = np.cos(th)
    X, Y = X * math.cos(r) - Y * math.sin(r), X * math.sin(r) + Y * math.cos(r)
    d = Y * math.cos(p) + Z * math.sin(p)
    f = Z * math.cos(p) - Y * math.sin(p)
    ok = d > .08
    d = np.maximum(d, .08)
    return h * f / d, h * X / d, ok


class Localizer(object):
    def __init__(self, tex, cam, loop):
        import cv2
        np = _np()
        self.cv2, self.np = cv2, np
        R = self.R = tex.shape[0]
        self.pad = R // 2
        n = self.n = R + 2 * self.pad
        t = np.full((n, n, 3), (112, 112, 114), np.uint8)
        t[self.pad:self.pad + R, self.pad:self.pad + R] = tex
        self.maps = []
        for s in (3.0, 1.2):
            m = cv2.GaussianBlur(t, (0, 0), s).astype(np.float32) / 255
            g = m.mean(2, keepdims=True)
            m = np.concatenate([(m - g) * 2, g], 2)
            self.maps.append((m, cv2.Sobel(m, cv2.CV_32F, 1, 0, ksize=3) / 8 * R,
                              cv2.Sobel(m, cv2.CV_32F, 0, 1, ksize=3) / 8 * R))
        v, u = np.mgrid[84:212:7, 4:222:7]
        u, v = u.ravel(), v.ravel()
        f, r, ok = cam_rays(cam, u.astype(float), v.astype(float))
        ok &= f < .75
        self.u, self.v = u[ok], v[ok]
        self.f, self.r = f[ok].astype(np.float32), r[ok].astype(np.float32)
        d = np.gradient(loop, axis=0)
        th = np.arctan2(d[:, 1], d[:, 0])
        c = []
        for i in range(0, len(loop), max(1, len(loop) // 80)):
            for o in (-.14, -.08, -.03, .03, .08):
                for dt in np.linspace(-.75, .75, 9):
                    c.append((loop[i, 0] - o * math.sin(th[i]), loop[i, 1] + o * math.cos(th[i]), th[i] + dt))
        self.cand = np.array(c, np.float32)

    def observe(self, img):
        np = self.np
        o = self.cv2.blur(img, (5, 5))[self.v, self.u].astype(np.float32) / 255
        w = np.percentile(o, 85, axis=0)
        o = np.minimum(o / np.maximum(w, .15) * .96, 1.2)
        g = o.mean(1, keepdims=True)
        return np.concatenate([(o - g) * 2, g], 1)

    def _px(self, p, sub=slice(None)):
        np = self.np
        c, s = np.cos(p[..., 2:3]), np.sin(p[..., 2:3])
        f, r = self.f[sub], self.r[sub]
        x = p[..., 0:1] + f * c - r * s
        y = p[..., 1:2] + f * s + r * c
        return (x, y, np.clip((x * self.R + self.pad).astype(np.int32), 0, self.n - 1),
                np.clip((y * self.R + self.pad).astype(np.int32), 0, self.n - 1))

    def on_mat(self, p):
        """화면에 보이는 바닥 중 매트가 차지하는 비율"""
        x, y, _, _ = self._px(self.np.asarray(p, float))
        return float(((x > 0) & (x < 1) & (y > 0) & (y < 1)).mean())

    def search(self, o, around=None):
        """어디 있는지 모를 때 코스 전체(around 를 주면 그 근처)에서 찾기"""
        np = self.np
        cand = self.cand
        if around is not None:
            a = (cand[:, 2] - around[2] + np.pi) % (2 * np.pi) - np.pi
            k = (np.hypot(cand[:, 0] - around[0], cand[:, 1] - around[1]) < .4) & (np.abs(a) < 1.9)
            cand = cand[k]
        m, sub, e = self.maps[0][0], slice(None, None, 3), []
        for k in range(0, len(cand), 400):
            _, _, ix, iy = self._px(cand[k:k + 400], sub)
            e.append(np.minimum(((m[iy, ix] - o[None, sub]) ** 2).sum(2), .3).mean(1))
        e = np.concatenate(e)
        return min((self.refine(cand[j], o, 12) for j in np.argsort(e)[:6]), key=lambda z: z[1])

    def refine(self, p, o, it=6):
        np = self.np
        p = np.array(p, np.float64)
        for m, gx, gy in self.maps:
            for _ in range(it):
                x, y, ix, iy = self._px(p)
                d = m[iy, ix] - o
                w = 1 / (1 + (d * d).sum(1) / .03) ** 2
                GX, GY = gx[iy, ix], gy[iy, ix]
                J = np.stack([GX, GY, GX * (-(y - p[1]))[:, None] + GY * (x - p[0])[:, None]], 2).reshape(-1, 3)
                Jw = J * np.repeat(w, 4)[:, None]
                st = np.linalg.solve(Jw.T.dot(J) + np.diag([.5, .5, .05]), Jw.T.dot(d.ravel()))
                st = np.clip(st, -.04, .04)
                p -= st
                if np.abs(st).max() < 2e-4:
                    break
        _, _, ix, iy = self._px(p)
        e = ((self.maps[1][0][iy, ix] - o) ** 2).sum(1)
        return p, float((e / (e + .05)).mean())


def body_gap(cx, cy, th, px, py):
    """차체(앞쪽 집게는 폭이 좁음)와 콘 중심 사이 거리"""
    np = _np()
    dx, dy = px - cx, py - cy
    c, s = np.cos(th), np.sin(th)
    x = dx * c + dy * s
    y = np.abs(-dx * s + dy * c)
    a = np.hypot(np.maximum(np.maximum(-REAR - x, x - TRACK), 0), np.maximum(y - HALF_W, 0))
    b = np.hypot(np.maximum(np.maximum(TRACK - x, x - FRONT), 0), np.maximum(y - GRIP_W, 0))
    return np.minimum(a, b)


class Planner(object):
    def __init__(self, loop):
        np = self.np = _np()
        d = np.hypot(*np.diff(np.vstack([loop, loop[:1]]), axis=0).T)
        loop, d = loop[d > 1e-6], d[d > 1e-6]
        c = np.r_[0, np.cumsum(d)]
        self.L = float(c[-1])
        n = self.n = int(self.L / .01)
        self.ds = self.L / n
        s = np.linspace(0, self.L, n, endpoint=False)
        q = np.vstack([loop, loop[:1]])
        P = np.c_[np.interp(s, c, q[:, 0]), np.interp(s, c, q[:, 1])]
        k = np.hanning(9)
        k /= k.sum()
        P = np.stack([np.convolve(np.r_[P[-4:, i], P[:, i], P[:4, i]], k, 'valid') for i in (0, 1)], 1)
        T = np.roll(P, -1, 0) - np.roll(P, 1, 0)
        T /= np.hypot(*T.T)[:, None]
        self.P = P
        self.N = np.c_[-T[:, 1], T[:, 0]]            # 진행 방향의 오른쪽 = 코스 바깥쪽
        self.TH = np.arctan2(T[:, 1], T[:, 0])
        self.cur = None                               # 지금 비켜 가는 경로

    def wrap(self, a):
        return (a + self.L / 2) % self.L - self.L / 2

    def near(self, x, y):
        np = self.np
        i = ((self.P[:, 0] - np.asarray(x)[..., None]) ** 2 + (self.P[:, 1] - np.asarray(y)[..., None]) ** 2).argmin(-1)
        return i, (x - self.P[i, 0]) * self.N[i, 0] + (y - self.P[i, 1]) * self.N[i, 1]

    def _e(self, x):
        x = self.np.clip(x, 0, 1)
        return x * x * (3 - 2 * x)

    def offset(self, i, pr):
        """pr: s0,d0,t,ramp,s1,t2,s2. s0 에서 d0 -> t, s1 부터 t2, s2 부터 0(선)"""
        np = self.np
        s0, d0, t, rp, s1, t2, s2 = pr
        x = self.wrap(i * self.ds - s0)
        x = np.where(x < -.3, x + self.L, x)
        a, b = (s1 - s0) % self.L, (s2 - s0) % self.L
        return d0 + (t - d0) * self._e(x / rp) + (t2 - t) * self._e((x - a) / .22) - t2 * self._e((x - b) / .22)

    def steer(self, x, y, th, speed, bias, pr):
        np = self.np
        i, d = self.near(x, y)
        j = (i + int(round(LOOK / self.ds))) % self.n
        off, oj = (0., 0.) if pr is None else (self.offset(i, pr), self.offset(j, pr))
        gx = self.P[j, 0] + self.N[j, 0] * oj - x
        gy = self.P[j, 1] + self.N[j, 1] * oj - y
        L = np.maximum(np.hypot(gx, gy), .05)
        a = (np.arctan2(gy, gx) - th + np.pi) % (2 * np.pi) - np.pi
        k = np.where(np.abs(a) < 1.57, 2 * np.sin(a) / L, np.sign(a) * 2 / L)
        lim = .95 * speed
        return np.clip(V_K * speed * k / K_W + bias, -lim, lim), i, d - off

    def rollout(self, x, y, th, cones, pr, dist):
        """후보마다 끝까지 미리 달려 보고 콘과의 최소 간격을 구한다"""
        np = self.np
        n, st, sp = len(pr[2]), .025, .18
        X, Y, H, g, o = np.full(n, x), np.full(n, y), np.full(n, th), np.full(n, 9.), np.zeros(n)
        for _ in range(int(dist / st)):
            s = self.steer(X, Y, H, sp, 0., pr)[0]
            H = H + K_W * s * st / (V_K * sp)
            X = X + st * np.cos(H)
            Y = Y + st * np.sin(H)
            g = np.minimum(g, body_gap(X[:, None], Y[:, None], H[:, None], cones[None, :, 0], cones[None, :, 1]).min(1))
            fx, fy = X + .28 * np.cos(H), Y + .28 * np.sin(H)     # 카메라가 보는 곳이 매트를 벗어나면 위치를 잃는다
            o = np.maximum(o, np.maximum(np.abs(fx - .5), np.abs(fy - .5)) - .5)
        self.out = o
        return g

    def choose(self, x, y, th, cones):
        """갈 수 있으면 True (경로는 self.cur), 물러나야 하면 False"""
        np = self.np
        x, y, th = float(x), float(y), float(th)
        i, d = self.near(x, y)
        s = float(i * self.ds)
        C = []
        for p in cones:
            k, dc = self.near(p[0], p[1])
            r = float(self.wrap(k * self.ds - s))
            if -.25 < r < .70 and abs(dc) < .5:
                C.append((r, p[0], p[1]))
        if not C or min(c[0] if c[0] > 0 else 0 for c in C) > PLAN_AT:
            self.cur = None
            return True
        C.sort()
        last = C[0][0]
        for c in C:
            if c[0] - last < .55:
                last = c[0]
        A = np.array([c[1:] for c in C])
        g0 = float(body_gap(x, y, th, A[:, 0], A[:, 1]).min())
        need = max(CONE_R + .004, min(CONE_R + CONE_MARGIN, g0 - .004))   # 이미 콘 옆이면 더 가까워지지만 않게
        dist = min(max(last, 0) + .45, 1.2)
        if self.cur is not None:                       # 지금 경로가 아직 안전하면 유지
            pr = tuple(np.array([v]) for v in self.cur)
            if self.rollout(x, y, th, A, pr, dist)[0] > min(need, CONE_R + .6 * CONE_MARGIN):
                return True
        T = [0.] + [v for z in np.arange(.02, IN_MAX + .001, .02) for v in (-z, z) if v <= OUT_MAX]
        Rm = (.10, .18, .28)
        e = (s + last + REAR + .04) % self.L
        t = np.array([v for v in T for _ in Rm])
        rp = np.array([q for _ in T for q in Rm])
        n = len(t)
        d0 = float(np.clip(d, -.2, .2))
        e1, t2 = np.full(n, e), t.copy()
        mid = [(a[0] + b[0]) / 2 for a, b in zip(C, C[1:]) if b[0] - a[0] > .12 and b[0] <= last + 1e-6 and b[0] > .05]
        if mid:                                        # 콘이 여러 개면 사이에서 이동량을 바꾸는 후보도 본다
            Z = np.arange(-.24, .17, .04)
            Q = [(a, b, m) for m in mid[:2] for a in Z for b in Z if abs(a - b) > .05]
            t = np.r_[t, [a for a, _, _ in Q]]
            t2 = np.r_[t2, [b for _, b, _ in Q]]
            rp = np.r_[rp, np.full(len(Q), .18)]
            e1 = np.r_[e1, [(s + max(m - .06, 0.)) % self.L for _, _, m in Q]]
            n = len(t)
        g = self.rollout(x, y, th, A, (np.full(n, s), np.full(n, d0), t, rp, e1, t2, np.full(n, e)), dist)
        w1, w2 = [np.abs(q) * np.where(q > 0, 1.25, 1.) for q in (t, t2)]
        cost = .5 * (w1 + w2) + .15 * np.abs(t2 - t) - .05 * rp - .8 * np.minimum(g - CONE_R - CONE_MARGIN, .015)
        cost += 1.5 * np.maximum(self.out - .06, 0)
        cost[g < need] = 9
        k = int(cost.argmin())
        if cost[k] >= 9:
            return False
        self.cur = (s, d0, float(t[k]), float(rp[k]), float(e1[k]), float(t2[k]), e)
        return True

    def back_turn(self, x, y, th):
        """물러날 때의 회전 속도: 코스 방향으로 차체를 맞춘다"""
        a = (self.TH[int(self.near(x, y)[0])] - th + math.pi) % (2 * math.pi) - math.pi
        return max(-.25, min(.25, a))


class ConeFinder(object):
    def __init__(self, path, dev, half):
        import torch
        import torch.nn as nn

        def b(i, o, st=1, d=1):
            return nn.Sequential(nn.Conv2d(i, o, 3, st, d, d, bias=False), nn.BatchNorm2d(o), nn.ReLU(True))
        c = 16
        net = nn.Sequential(b(3, 16, 2), b(16, c, 1), b(c, c * 2, 2), b(c * 2, c * 2), b(c * 2, c * 2, 1, 2),
                            b(c * 2, c * 2, 1, 4), b(c * 2, c * 2, 1, 8), b(c * 2, c * 2, 1, 1), nn.Conv2d(c * 2, 1, 1))
        sd = torch.load(path, map_location="cpu")
        net.load_state_dict({k[2:]: v for k, v in sd.items()})     # 'f.0.0.weight' -> '0.0.weight'
        self.net = net.to(dev).eval()
        if half:
            self.net = self.net.half()
        self.torch, self.dev, self.half = torch, dev, half

    def __call__(self, img, th=CONE_TH):
        import cv2
        np = _np()
        t = self.torch.from_numpy(np.ascontiguousarray(img[CONE_TOP:])).to(self.dev).permute(2, 0, 1)[None]
        t = (t.half() if self.half else t.float()) / 255 - .45
        with self.torch.no_grad():
            z = self.torch.sigmoid(self.net(t))[0, 0].float().cpu().numpy()
        m = cv2.dilate(z, np.ones((5, 5), np.uint8))
        out = []
        for y, x in zip(*np.where((z == m) & (z > th))):
            y0, y1, x0, x1 = max(0, y - 1), min(z.shape[0], y + 2), max(0, x - 1), min(z.shape[1], x + 2)
            w = z[y0:y1, x0:x1]
            yy, xx = np.mgrid[y0:y1, x0:x1]
            out.append((((w * xx).sum() / w.sum() + .5) * 4 - .5,
                        ((w * yy).sum() / w.sum() + .5) * 4 - .5 + CONE_TOP, float(z[y, x])))
        return out


def np_dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


class ConeDriver(object):
    """step(img, now, speed) -> (left, right, route, state)"""

    def __init__(self, map_npz, cone_pth, dev, half, log=print):
        np = self.np = _np()
        z = np.load(map_npz)
        self.cam = [float(v) for v in z["cam"]]
        self.loc = Localizer(z["tex"], self.cam, z["loop"])
        self.pl = Planner(z["loop"])
        self.find = ConeFinder(cone_pth, dev, half)
        self.log = log
        self.reset()

    def reset(self):
        self.pose, self.err, self.t_ok, self.t_last = None, 1., 0., None
        self.cones = []              # [x, y, 본 횟수, 연속으로 안 보인 횟수]
        self.steer, self.bias, self.cmd = 0., 0., (0., 0.)
        self.back, self.n_back, self.back_s, self.blocked = 0., 0, None, False
        self.need_plan, self.n, self.pl.cur = True, 0, None
        self.off, self.doubt, self.guess = 0., 0, None

    # ---- 위치
    def _locate(self, img, dt):
        o = self.loc.observe(img)
        if self.pose is not None:
            v, w = self.cmd                                   # 직전 바퀴 출력으로 움직인 만큼 먼저 옮긴다
            p = self.pose.copy()
            th = p[2]
            p[2] += w * dt
            p[0] += v * dt * math.cos(th) - CAM_FWD * w * dt * math.sin(th)
            p[1] += v * dt * math.sin(th) + CAM_FWD * w * dt * math.cos(th)
            q, e = self.loc.refine(p, o)
            if e < LOST_ERR and math.hypot(q[0] - p[0], q[1] - p[1]) < .06 and abs(q[2] - p[2]) < .35:
                self.pose, self.err = q, e
                self.doubt = self.doubt + 1 if e > DOUBT_ERR else 0
                if self.doubt >= 6:                           # 엉뚱한 곳에 맞춰졌을 수 있음
                    self.doubt = -12
                    q2, e2 = self.loc.search(o, q)
                    if e2 < e - .05 and self.loc.on_mat(q2) > MIN_MAT:
                        self.log("[콘] 위치 바로잡음 (%.2f, %.2f) -> (%.2f, %.2f)" % (q[0], q[1], q2[0], q2[1]))
                        self.pose, self.err, self.cones, self.need_plan = q2, e2, [], True
                return True
            self.err = e
            return False
        q, e = self.loc.search(o)
        self.err = e
        if e < LOST_ERR - .05 and self.loc.on_mat(q) > MIN_MAT:
            if self.guess is not None and np_dist(q, self.guess) < .03:   # 두 번 연속 같은 곳이어야 믿는다
                self.pose, self.guess, self.doubt = q, None, 0
                return True
            self.guess = q
        else:
            self.guess = None
        return False

    # ---- 콘
    def _update_cones(self, img):
        np = self.np
        x, y, th = self.pose
        c, s = math.cos(th), math.sin(th)
        seen = []
        for u, v, p in self.find(img):
            f, r, ok = cam_rays(self.cam, np.array([u]), np.array([v]))
            f, r = float(f[0]), float(r[0])
            if not ok[0] or f > .60:
                continue
            X, Y = x + f * c - r * s, y + f * s + r * c
            if -.02 < X < 1.02 and -.02 < Y < 1.02:           # 매트 밖의 콘은 무시
                seen.append((X, Y, f))
        hit = set()
        for X, Y, f in seen:
            j = min(range(len(self.cones)), key=lambda j: math.hypot(self.cones[j][0] - X, self.cones[j][1] - Y)) if self.cones else None
            if j is not None and math.hypot(self.cones[j][0] - X, self.cones[j][1] - Y) < .06:
                k = self.cones[j]
                a = .5 if f < .3 else .25
                nx, ny = k[0] + a * (X - k[0]), k[1] + a * (Y - k[1])
                k[0], k[1], k[2], k[3] = nx, ny, k[2] + 1, 0
                hit.add(j)
                if k[2] == 2:
                    self.need_plan = True
                    self.log("[콘] 발견: 매트 (%.2f, %.2f)" % (nx, ny))
            else:
                self.cones.append([X, Y, 1, 0])
                hit.add(len(self.cones) - 1)
        for j, k in enumerate(self.cones):
            if j in hit:
                continue
            dx, dy = k[0] - x, k[1] - y
            f, r = dx * c + dy * s, -dx * s + dy * c
            if .08 < f < .30 and abs(r) < .02 + .8 * f:        # 보여야 할 자리인데 안 보임
                k[3] += 1
            elif k[2] < 2:
                k[3] += 1
        keep = [k for k in self.cones if k[3] < (3 if k[2] < 2 else 8)]
        if len(keep) != len(self.cones):
            self.need_plan = True
        self.cones = keep

    def known(self):
        return [(k[0], k[1]) for k in self.cones if k[2] >= 2]

    # ---- 한 프레임
    def step(self, img, now, speed):
        np = self.np
        dt = 0. if self.t_last is None else min(now - self.t_last, .5)
        self.t_last = now
        if self._locate(img, dt):
            self.t_ok = now
        elif now - self.t_ok > LOST_STOP_SEC:
            self.pose, self.cmd, self.steer = None, (0., 0.), 0.
            return 0., 0., "정지", "위치 찾는 중"
        if self.pose is None:
            self.cmd = (0., 0.)
            return 0., 0., "정지", "위치 찾는 중"
        self._update_cones(img)
        th = self.pose[2]
        x, y = self.pose[0] - CAM_FWD * math.cos(th), self.pose[1] - CAM_FWD * math.sin(th)
        self.n += 1
        known = self.known()
        if self.back <= 0 and (self.need_plan or (known and self.n % 6 == 0)):
            self.need_plan = False
            if self.pl.choose(x, y, th, known):
                self.blocked = False
            else:
                self.pl.cur = None
                i = float(self.pl.near(x, y)[0] * self.pl.ds)
                if self.back_s is not None and abs(self.pl.wrap(i - self.back_s)) > .25:
                    self.n_back = 0
                self.back_s = i
                if self.n_back >= MAX_BACK:
                    self.blocked = True
                else:
                    self.n_back += 1
                    self.back = .05
        if self.blocked:                                      # 콘을 치우면 다시 출발
            self.need_plan = self.n % 6 == 0
            self.cmd, self.steer = (0., 0.), 0.
            return 0., 0., "정지", "비켜 갈 자리 없음 (콘을 옮겨 주세요)"
        if self.back > 0:
            w = self.pl.back_turn(x, y, th)
            s = max(-.5 * speed, min(.5 * speed, w / K_W))
            self.back -= V_K * speed * dt
            if self.back <= 0:
                self.need_plan = True
            self.cmd, self.steer = (-V_K * speed, K_W * s), 0.
            return -speed + s, -speed - s, "물러나는 중", "주행 중"
        s, i, cte = self.pl.steer(x, y, th, speed, self.bias, self.pl.cur)
        cte = float(cte)
        if abs(cte) < .04:                                    # 좌우 바퀴 차이는 달리면서 스스로 맞춘다
            self.bias = max(-.04, min(.04, self.bias - .10 * cte * dt * speed / .18))
        self.steer += .5 * (float(s) - self.steer)
        self.cmd = (V_K * speed, K_W * (self.steer - self.bias))
        self.off = float(self.pl.offset(i, self.pl.cur)) if self.pl.cur is not None else 0.
        route = "본선" if abs(self.off) < .02 else ("콘 회피(왼쪽)" if self.off < 0 else "콘 회피(오른쪽)")
        l, r = speed + self.steer, speed - self.steer
        return max(0., min(1., l)), max(0., min(1., r)), route, "주행 중"

# ---- diag_route.py 내장 ----
import math

K_TURN = 1.0                   # 회전(rad/s) = K_TURN * 조향 (실물 사선 주행에서 0.7~1.05)
SHIFT = 0.070                  # 사선 테이프에서 왼쪽으로 비켜 가는 거리
DIAG_A, DIAG_B = (0.577, 0.747), (0.847, 0.444)      # 사선 테이프 위 두 점
GATE_X, GATE_Y, GATE_TH = (0.30, 0.44), 0.78, 0.42   # 카메라가 여기 오면 멈춰서 본다
GATE_ERR = 0.43                # 화면과 도면이 이보다 잘 맞아야 위치를 믿는다
GATE_ERR2, GATE_GAP = 0.51, 0.03      # 수거함 같은 것이 놓여 화면이 도면과 덜 맞을 때: 콘이 보이면 이 값까지 후보로 보고, 멈춰서 다른 자리들보다 GATE_GAP 만큼 더 맞으면 믿는다
GATE_FAR = 0.62                # 정상 경로에 콘이 보이면 카메라가 여기까지 지나쳤어도 물러나서 사선으로 간다
DIAG_LOST_ERR = 0.52
LOOK_SEC, LOOK_N = 1.0, 6      # 멈춰서 보는 시간과 최소 화면 수
LOOK_TH = 0.18                 # 멈춰서 볼 때는 희미한 콘도 센다 (선 위에 있는 것만, 여러 장의 절반 이상)
ON_PATH = 0.055                # 콘이 선에서 이 거리 안이면 그 길이 막힌 것
LOOK_AHEAD = 0.09
BACK_X, BACK_SEC = 0.33, 1.5    # 갈림길을 지나쳐 섰으면 카메라가 여기 올 때까지 물러난 뒤 꺾는다. BACK_SEC: 계산한 시간에 더하는 여유
STEER_MAX = 0.95               # 속도 대비 최대 조향
DIAG_SPEED = 0.35              # 사선에서의 최고 속도
LOST_SEC = 1.0                 # 사선에서 위치를 이만큼 잃으면 정지
NEAR_F, NEAR_R = 0.24, 0.06    # 바로 앞 콘이면 정지 (갈림길을 못 알아본 경우 포함)
BODY_W = 0.0955                # 차체 반폭 + 여유 3mm (12-23 15:10 실물: 여유가 커서 지나갈 수 있는 큐브 앞에서 멈췄음). 사선 옆의 큐브와 수거함을 볼 때 쓴다
BOX_R, BOX_H = 0.022, 0.068      # GUI 에 그릴 콘 상자 크기 (받침 반폭, 높이). 판단에는 쓰지 않음
MERGED_Y = 0.36                # 사선이 본선에 붙어 나란해진 뒤 (카메라 y). 여기부터는 멈춰서 집어도 된다
REARM = 8.0                    # 갈림길을 지난 뒤 (속도 x 초) 만큼 달려야 다시 살핀다


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def looks_cone(img, u, v):
    """콘 후보 (u, v = 받침) 둘레가 주황색인지. 빨강 큐브나 수거함을 콘으로 잘못 보는 것을 막는다"""
    import cv2
    u, v = int(round(u)), int(round(v))
    import pick_vision                               # 화면이 푸르게 나올 때는 색을 되돌려서 본다
    p = pick_vision.balance(img)[max(0, v - 14):v + 4, max(0, u - 7):u + 8]
    if p.size == 0:
        return False
    h = cv2.cvtColor(p, cv2.COLOR_BGR2HSV).astype(int)
    H, on, n = h[..., 0], (h[..., 1] >= 70) & (h[..., 2] >= 40), float(p.shape[0] * p.shape[1])
    orange, red = (on & (H >= 6) & (H <= 28)).sum() / n, (on & ((H <= 4) | (H >= 168))).sum() / n
    green = (on & (H >= 36) & (H <= 95)).sum() / n
    if orange < .10 or orange < red or orange < green:
        return False
    return not (u < 12 and red > .10)               # 화면 왼쪽 끝은 노랗게 나와서 빨강이 주황처럼 보인다


def _dense(P, n=300):
    import numpy as np
    P = np.array(P, float)
    c = np.r_[0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
    s = np.linspace(0, c[-1], n)
    return np.c_[np.interp(s, c, P[:, 0]), np.interp(s, c, P[:, 1])]


def diag_path():
    """도는 중심이 따라갈 길: 노랑 앞 -> (일찍 꺾기) -> 사선 왼쪽 -> 주황에서 본선 합류"""
    import numpy as np
    a, b = np.array(DIAG_A), np.array(DIAG_B)
    t = (b - a) / np.hypot(*(b - a))
    n = np.array([t[1], -t[0]])                     # 진행 방향의 왼쪽
    p, q = a + n * SHIFT - t * .09, a + n * SHIFT + t * .385
    g = np.radians(np.arange(0, -91, -10))          # 합류: 본선을 넘지 않게 왼쪽에서 붙어 모서리를 따라 계속 왼쪽으로 돈다
    arc = [(.703 + .142 * math.cos(v), .288 + .142 * math.sin(v)) for v in g]
    P = _dense([(.22, .85), (.29, .840), tuple(p), tuple(q), (.833, .335)] + arc + [(.50, .146)], 700)
    k = np.hanning(61)
    k /= k.sum()
    pad = 30
    Q = np.vstack([2 * P[0] - P[pad:0:-1], P, 2 * P[-1] - P[-2:-pad - 2:-1]])
    return np.stack([np.convolve(Q[:, i], k, 'valid') for i in (0, 1)], 1)


class DiagDriver(object):
    """step(img, now, speed) -> None(도로 모델이 운전) 또는 (left, right, route, state)"""

    def __init__(self, map_npz, cone_pth, dev, half, log=print):
        import numpy as np
        self.np, self.log = np, log
        self.tell = lambda s: None                  # 진행 기록을 GUI 로 보내는 함수 (AutoDriver 가 지정)
        z = np.load(map_npz)
        self.cam = [float(v) for v in z["cam"]]
        self.loc = Localizer(z["tex"], self.cam, z["loop"])
        self.loc_loop = z["loop"]
        c = self.loc.cand                           # 갈림길로 다가오는 자세만 찾는다 (전체 탐색은 느림)
        k = (c[:, 0] > .10) & (c[:, 0] < .48) & (c[:, 1] > .72) & (c[:, 2] > -.6) & (c[:, 2] < 1.5)
        self.all_cand, self.loc.cand = c, c[k]
        self.near_cand = c[(c[:, 0] > .24) & (c[:, 0] < GATE_FAR + .04) & (c[:, 1] > .72) & (abs(c[:, 2]) < .9)]
        self.find = ConeFinder(cone_pth, dev, half)
        L = z["loop"]
        i = int(np.hypot(L[:, 0] - .50, L[:, 1] - .846).argmin())
        L = np.roll(L, -i, 0)
        j = int(np.hypot(L[:, 0] - .851, L[:, 1] - .47).argmin())
        self.normal = _dense(L[:j + 1])             # 정상 경로: 노랑 교차점 다음 ~ 사선이 합류하기 전
        self.diag = _dense([DIAG_A, DIAG_B])
        self.path = P = diag_path()
        T, C = np.gradient(P, axis=0), []           # 사선에서 위치를 놓쳤을 때 다시 찾을 자세들
        for i in range(40, len(P), 18):
            h = math.atan2(T[i, 1], T[i, 0])
            for o in (-.05, 0., .05):
                for a in (-.4, -.2, 0., .2, .4):
                    C.append((P[i, 0] - o * math.sin(h) + CAM_FWD * math.cos(h + a),
                              P[i, 1] + o * math.cos(h) + CAM_FWD * math.sin(h + a), h + a))
        self.diag_cand = np.array(C, np.float32)
        self.want_here = None                       # 집기 코드가 넣는 함수 (매트 위치) -> 여기서 집거나 놓을 것이 있는지
        self.things = []                            # 집기 코드가 알려 주는 큐브와 수거함 [(X, Y, 반지름)]
        self.reset()

    def reset(self):
        self.pick_first = False                     # 정상 경로가 막혔는데 집을 것이 여기서 닿음: 집기 코드가 가져간다
        self.ask_scan, self.scanned = False, False  # 사선으로 가기 전에 집기 코드가 사선 쪽을 둘러보게 한다
        self.took = 0                               # 사선으로 돌아간 횟수
        self.mode = "road"                          # road / look / diag
        self.pose, self.err, self.t_last, self.t_ok = None, 1., None, 0.
        self.guess, self.n, self.run, self.passed = None, 0, 0., False
        self.votes, self.sure, self.t_look, self.back_until = [], [], 0., 0.
        self.steer, self.bias, self.cmd = 0., 0., (0., 0.)
        self.hold, self.checked, self.prior = 0., False, 0
        self.stopped = False
        self.near_try, self.near_t, self.near_why = 0, -9., ""
        self.near_n, self.cones, self.hit, self.look_msg = 0, [], 0, ""
        self.cone_n, self.cone_told = 0, False      # 진행 기록용: 콘이 이어서 보인 화면 수
        self.raw, self.view = None, None            # GUI 표시용: 판단에 쓴 화면과 그 화면의 콘

    def free(self):
        """멈춰서 집거나 둘러봐도 되는지. 갈림길 확인 중과 사선 위에서는 안 된다"""
        return self.mode == "road" or (self.mode == "diag" and self.pose is not None and
                                        self.pose[1] < MERGED_Y and _wrap(self.pose[2]) < -1.1)

    def rest(self, moved):
        """집기 코드가 멈췄다가 이어서 달리기 직전에 부른다. moved: 그 사이에 차체를 움직였는지"""
        self.t_last, self.cmd, self.near_n, self.raw, self.pick_first = None, (0., 0.), 0, None, False
        if self.mode == "diag" and moved:           # 사선이 끝난 자리에서 집고 돌아옴: 도로 모델이 이어서 간다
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
        return [(c[0], c[1]) for c in self.cones]

    # ---- 위치
    def _track(self, img, dt):
        """지금 자세에서 이어서 맞춘다. 성공하면 True"""
        o = self.loc.observe(img)
        p, th = self.pose.copy(), self.pose[2]
        v, w = self.cmd
        p[2] += w * dt
        p[0] += v * dt * math.cos(th) - CAM_FWD * w * dt * math.sin(th)
        p[1] += v * dt * math.sin(th) + CAM_FWD * w * dt * math.cos(th)
        q, e = self.loc.refine(p, o)
        self.err = e
        if e < DIAG_LOST_ERR and math.hypot(q[0] - p[0], q[1] - p[1]) < .06 and abs(q[2] - p[2]) < .35:
            self.pose = q
            return True
        return False

    def _search(self, img, cand=None, top=3):
        """갈림길로 다가오는 자세 전체에서 찾기 (JETANK 에서 빠르게 돌도록 점과 후보를 줄임)"""
        np, L, o = self.np, self.loc, self.loc.observe(img)
        cand = L.cand if cand is None else cand
        sub = slice(None, None, 4)
        e = []
        for k in range(0, len(cand), 400):
            _, _, ix, iy = L._px(cand[k:k + 400], sub)
            e.append(np.minimum(((L.maps[0][0][iy, ix] - o[None, sub]) ** 2).sum(2), .3).mean(1))
        return min((L.refine(cand[j], o, 8) for j in np.argsort(np.concatenate(e))[:top]), key=lambda z: z[1])

    def _really_here(self, img):
        """멈춘 자리에서 코스 전체와 비교해 정말 노란 갈림길 앞인지 확인 (다른 색 칸 앞에서 착각하지 않게)"""
        np, p, c = self.np, self.pose, self.all_cand
        q, e = self._search(img, c, 8)
        if not (e > self.err - .02 or math.hypot(q[0] - p[0], q[1] - p[1]) < .08):
            return False
        if self.err < GATE_ERR:
            return True
        far = (np.hypot(c[:, 0] - p[0], c[:, 1] - p[1]) > .2) | (np.abs((c[:, 2] - p[2] + math.pi) % (2 * math.pi) - math.pi) > .8)
        return self._search(img, c[far], 8)[1] - self.err > GATE_GAP      # 다른 자리로는 이만큼 잘 맞지 않아야 한다

    def _find_on_diag(self, img, lost):
        """사선에서 위치를 놓쳤을 때: 마지막 위치보다 조금 뒤 ~ 앞쪽에서 다시 찾는다"""
        np, p, c = self.np, self.pose, self.diag_cand
        k = np.hypot(c[:, 0] - p[0], c[:, 1] - p[1]) < .22
        if not k.any():
            return False
        q, e = self._search(img, c[k], 4)
        far = math.hypot(q[0] - p[0], q[1] - p[1])
        if e < (.49 if lost else self.err - (.008 if far < .06 else .04)) and far < .25:
            self.pose, self.err = q, e
            return True
        return False

    def warm_up(self):
        """첫 계산이 느려서 출발 전에 한 번 돌려 둔다"""
        img = self.np.full((224, 224, 3), 128, self.np.uint8)
        self._see(img)
        self._search(img)

    def _acquire(self, img, lim=GATE_ERR):
        """갈림길 근처인지 찾는다. 두 번 이어서 같은 곳이어야 믿는다"""
        q, e = self._search(img)
        self.err = e
        if e < lim and self.loc.on_mat(q) > .45:
            g, self.guess = self.guess, q
            if g is not None and math.hypot(q[0] - g[0], q[1] - g[1]) < .07 and abs(q[2] - g[2]) < .3:
                self.pose, self.guess = q, None
        else:
            self.guess = None

    # ---- 콘
    def _see(self, img, th=.35):
        """[(앞, 오른쪽)] 카메라 기준 콘 위치"""
        np, out = self.np, []
        raw = []
        for u, v, p in self.find(img, th):
            f, r, ok = cam_rays(self.cam, np.array([u]), np.array([v]))
            if ok[0] and f[0] < .75 and looks_cone(img, u, v):
                out.append((float(f[0]), float(r[0])))
                raw.append((float(u), float(v), p))
        self.raw = (img, raw, out)
        return out

    def _pixel(self, f, r, z):
        """바닥에서 높이 z 인 점 (앞 f, 오른쪽 r) -> 화면 좌표 (cam_rays 의 반대)"""
        fx, fy, cx, cy, p, ro, h, k = self.cam
        d = h - z
        Z, Y = f * math.cos(p) + d * math.sin(p), d * math.cos(p) - f * math.sin(p)
        X, Y = r * math.cos(ro) + Y * math.sin(ro), Y * math.cos(ro) - r * math.sin(ro)
        s = math.hypot(X, Y)
        th = math.atan2(s, Z)
        q = th
        for _ in range(6):
            q -= (q * (1 + k * q * q) - th) / (1 + 3 * k * q * q)
        return cx + fx * q * X / max(s, 1e-6), cy + fy * q * Y / max(s, 1e-6)

    def _make_view(self, now):
        """방금 판단에 쓴 콘을 GUI 가 그릴 수 있게 정리: [왼쪽, 위, 오른쪽, 아래, 확률 %, 정상 경로를 막는지]"""
        img, raw, out = self.raw
        mat = self._to_mat(out) if self.pose is not None else [None] * len(out)
        box = []
        for (_, _, p), (f, r), m in zip(raw, out, mat):
            q = [self._pixel(f + a * BOX_R, r + b * BOX_R, 0.) for a in (-1, 1) for b in (-1, 1)] + [self._pixel(f, r, BOX_H)]
            x, y = [c[0] for c in q], [c[1] for c in q]
            box.append([round(min(x), 1), round(min(y), 1), round(max(x), 1), round(max(y), 1), int(round(p * 100)),
                        int(m is not None and self._dist(self.normal, m) < ON_PATH)])
        self.view = (img, now, box)

    def _to_mat(self, s):
        x, y, th = self.pose
        c, d = math.cos(th), math.sin(th)
        return [(x + f * c - r * d, y + f * d + r * c) for f, r in s]

    def _dist(self, line, c):
        return float(self.np.hypot(line[:, 0] - c[0], line[:, 1] - c[1]).min())

    # ---- 한 프레임
    def step(self, img, now, speed):
        dt = 0. if self.t_last is None else min(now - self.t_last, .5)
        self.t_last = now
        self.n += 1
        self.raw = None
        res = (self._look if self.mode == "look" else self._diag if self.mode == "diag" else self._road)(img, now, dt, speed)
        if self.raw is not None:
            self._tell_cone([o for o, r in zip(self.raw[2], self.raw[1]) if r[2] > .35])
            try:
                self._make_view(now)
            except Exception:                       # 표시용이라 실패해도 주행에는 영향 없음
                self.view = None
        return res

    def _tell_cone(self, seen):
        """콘이 이어서 세 번 보이면 한 번만 기록하고, 한동안 안 보이면 다음 콘을 기다린다"""
        self.cone_n = min(self.cone_n + 1, 12) if seen else max(self.cone_n - 1, 0)
        if self.cone_n == 0:
            self.cone_told = False
        elif self.cone_n >= 3 and not self.cone_told:
            self.cone_told, self.cone_n = True, 12
            self.tell("트래픽콘 인식 (카메라 앞 약 %.0fcm)" % (min(math.hypot(f, r) for f, r in seen) * 100))

    def _road(self, img, now, dt, speed):
        self.cmd = (V_K * speed, 0.)
        seen = self._see(img)
        self.near_n = min(self.near_n + 1, 5) if any(.02 < f < NEAR_F and abs(r) < NEAR_R for f, r in seen) \
            else max(self.near_n - 1, 0)
        lim = GATE_ERR2 if any(f < .55 for f, r in seen) else GATE_ERR      # 콘이 보일 때만 느슨하게 (멈춰서 다시 확인한다)
        if self.near_n:
            self.near_t = now
        elif now - self.near_t > 2.:
            self.near_try, self.near_why = 0, ""
        if self.passed:
            self.run += speed * dt
            if self.run > REARM:
                self.passed = False
        elif self.pose is not None:
            if not self._track(img, dt) or self.err > lim:
                old = self.pose                     # 이어 맞추기 실패: 같은 화면에서 바로 다시 찾는다
                q, e = self._search(img)
                near = math.hypot(q[0] - old[0], q[1] - old[1]) < .10 and abs(q[2] - old[2]) < .5
                self.pose, self.err = (q if e < lim and near else None), e
            elif self.n % 6 == 0:                   # 엉뚱한 곳에 맞춰져 있지 않은지 다시 찾아 비교
                q, e = self._search(img)
                if e < self.err - .03 and math.hypot(q[0] - self.pose[0], q[1] - self.pose[1]) > .05:
                    self.pose, self.guess = None, q
            if self.pose is not None:
                x, y, th = self.pose
                on = any(self._dist(self.normal, c) < ON_PATH for c in self._to_mat(seen))
                self.prior += on
                if GATE_X[0] < x < (GATE_FAR if on else GATE_X[1]) and y > GATE_Y and abs(th) < (GATE_TH if x < .38 else .8) and self.err < lim:
                    return self._start_look(now)
                if x > GATE_FAR:
                    self.pose = None
        elif self.n % 4 == 0 and now > self.hold:
            self._acquire(img, lim)
        if self.near_n >= 3:                        # 콘을 치우면 다시 출발
            if self.near_try < 2 and self.stopped:      # 멈춘 화면으로 갈림길 앞인지 다시 찾는다
                self.near_try += 1
                q, e = self._search(img, self.near_cand, 5)
                self.log("[갈림길] 콘 앞에서 다시 찾음 (%.2f, %.2f, %.2f) 오차 %.3f" % (q[0], q[1], q[2], e))
                if e < GATE_ERR2 and GATE_X[0] - .02 < q[0] < GATE_FAR and q[1] > GATE_Y and abs(q[2]) < .8:
                    self.pose, self.err = q, e
                    return self._start_look(now)
                self.near_why = " (갈림길 앞이 아니라서 사선으로 갈 수 없음, 콘을 치우면 출발)"
            self.cmd, self.stopped = (0., 0.), True
            return 0., 0., "정지", "바로 앞에 콘" + self.near_why
        self.stopped = False
        return None

    def _start_look(self, now):
        self.log("[갈림길] 도착 (%.2f, %.2f) 오차 %.3f, 콘 확인" % (self.pose[0], self.pose[1], self.err))
        self.mode, self.t_look, self.votes, self.sure, self.cmd = "look", now, [], [], (0., 0.)
        self.checked, self.ask_scan, self.scanned = False, False, False
        self.cones, self.near_n, self.look_msg = [], 0, "갈림길 확인 중"
        return 0., 0., "정지", "갈림길 확인 중"

    def _look(self, img, now, dt, speed):
        self.cmd = (0., 0.)
        wait = (0., 0., "정지", self.look_msg)
        if self.ask_scan:                           # 집기 코드가 카메라를 돌리는 중
            return wait
        if now - self.t_look < .3:                  # 차체가 멈추고 화면이 따라올 때까지
            return wait
        if not self._track(img, 0.):
            if now - self.t_look > 5:               # 위치를 잃음: 처음부터 다시 찾기
                self.mode, self.pose = "road", None
            return wait
        if not self.votes and not self.checked:
            self.checked = True
            if not self._really_here(img):
                self.log("[갈림길] 다른 곳이라 계속 주행")
                self.mode, self.pose, self.hold, self.prior = "road", None, now + 6., 0
                self.near_why = " (갈림길을 알아보지 못해 사선으로 갈 수 없음, 콘을 치우거나 노란 칸 앞에 다시 놓아 주세요)"
                return None
        cs = self._to_mat(self._see(img, LOOK_TH))
        self.votes.append(cs)
        self.sure.append([c for c, r in zip(cs, self.raw[1]) if r[2] > .30])      # 사선이 막혔다고 할 때는 뚜렷한 콘만
        if len(self.votes) < LOOK_N or now - self.t_look < LOOK_SEC:
            return wait
        n = len(self.votes)
        hits = sum(any(self._dist(self.normal, c) < ON_PATH for c in v) for v in self.votes)
        nb = hits * 2 >= n or (hits > 0 and self.prior >= 3)      # 다가오면서 이미 여러 번 본 콘이면 한 장만으로도 인정
        db = sum(any(self._dist(self.diag, c) < min(ON_PATH, self._dist(self.normal, c)) for c in v) for v in self.sure) * 2 >= n
        self.cones = cs
        self.votes, self.sure, self.t_look = [], [], now - .3
        P = self.path
        x, y = [float(t) for t in self.pose[:2]]
        i = int(((P[:, 0] - x) ** 2 + (P[:, 1] - y) ** 2).argmin())
        if nb and self.want_here is not None and not self.scanned:
            self.ask_scan = True
            return wait
        if nb and self.want_here is not None and self.want_here(self.pose):
            self.pick_first, self.look_msg = True, "사선으로 가기 전에 가까운 것부터"
            return 0., 0., "정지", self.look_msg
        near = self._thing_on(P[i:][P[i:, 1] > .42]) if nb and not db else None      # 본선에 합류하는 곳부터는 평소 달리는 길이라 보지 않는다. 멀리서 본 자리는 10cm 까지 틀린다
        if near is not None:
            if self.look_msg[:12] != "정상 경로에 콘, 사선":
                self.log("[갈림길] 사선을 막는 물건: 매트 %.2f, %.2f" % near)
            self.look_msg = "정상 경로에 콘, 사선 옆에 큐브나 수거함 (치워 주세요)"
            return 0., 0., "정지", self.look_msg
        if nb and db:
            if self.look_msg[:3] != "두 길":              # 처음 한 번만 자리를 남긴다
                self.log("[갈림길] 두 길 모두 콘: 내 자리 (%.2f, %.2f, %.0f도) 오차 %.3f, 콘 %s" % (self.pose[0], self.pose[1], math.degrees(self.pose[2]), self.err, ["%.2f,%.2f" % tuple(c) for c in cs]))
            q, e = self._search(img, self.near_cand, 5)      # 자리를 조금 잘못 알면 정상 경로의 콘이 사선 위로 보인다: 다시 찾아본다
            if e < self.err - .01 and math.hypot(q[0] - x, q[1] - y) > .02:
                self.log("[갈림길] 자리를 고침 (%.2f, %.2f, %.0f도) 오차 %.3f" % (q[0], q[1], math.degrees(q[2]), e))
                self.pose, self.err = q, e
                return wait
            self.look_msg = "두 길 모두 콘 (치워 주세요)"
            return 0., 0., "정지", self.look_msg
        self.log("[갈림길] 정상 경로 콘 %s -> %s" % ("있음" if nb else "없음", "사선 경로" if nb else "정상 경로"))
        self.tell("정상 경로에 트래픽콘이 있어서 사선 길로 우회하기로 결정" if nb else "정상 경로에 트래픽콘이 없어서 그대로 주행하기로 결정")
        self.passed, self.run, self.prior = True, 0., 0
        if nb:
            self.mode, self.t_ok, self.steer, self.bias, self.hit = "diag", now, 0., 0., 0
            self.took += 1
            self.back_until = now + BACK_SEC + 1.5 * (self.pose[0] - BACK_X) / (V_K * max(.1, min(speed, DIAG_SPEED))) if self.pose[0] > BACK_X + .01 else 0.
            return 0., 0., "사선 경로", "주행 중"
        self.mode, self.pose = "road", None
        return None

    def _diag(self, img, now, dt, speed):
        np = self.np
        speed = min(speed, DIAG_SPEED)
        ok = self._track(img, dt)
        if not ok or self.n % 6 == 0:               # 흰 바탕에서 이어 맞추기가 제자리에 머무는 일이 있어 주기적으로 다시 찾는다
            ok = self._find_on_diag(img, not ok) or ok
        if ok:
            self.t_ok = now
        elif now - self.t_ok > LOST_SEC:
            if self.pose[1] < .40:                  # 이미 본선 위: 도로 모델에게 맡긴다
                self.log("[갈림길] 모서리에서 위치를 잃음 -> 도로 모델")
                self.mode, self.pose, self.run = "road", None, 0.
                return None
            self.cmd = (0., 0.)
            return 0., 0., "정지", "사선에서 위치를 잃음 (손으로 옮겨 주세요)"
        cx, cy, th = [float(v) for v in self.pose]
        x, y = cx - CAM_FWD * math.cos(th), cy - CAM_FWD * math.sin(th)
        if now < self.back_until:
            if cx > BACK_X:
                self.cmd = (-V_K * speed, 0.)
                return -speed, -speed, "사선 경로", "주행 중"
            self.back_until = 0.
        P = self.path
        i = int(((P[:, 0] - x) ** 2 + (P[:, 1] - y) ** 2).argmin())
        d = np.hypot(P[:, 0] - x, P[:, 1] - y)
        far = np.where((np.arange(len(P)) > i) & (d > LOOK_AHEAD))[0]
        j = int(far[0]) if len(far) else len(P) - 1
        t = P[min(i + 2, len(P) - 1)] - P[max(i - 2, 0)]
        head = _wrap(th - math.atan2(t[1], t[0]))
        cte = (-(x - P[i, 0]) * t[1] + (y - P[i, 1]) * t[0]) / math.hypot(t[0], t[1])   # + = 오른쪽
        if (x < .74 and y < .25 and abs(cte) < .03 and abs(head) < .2) or i > len(P) - 60:
            self.log("[갈림길] 본선 합류")
            self.tell("사선 길을 지나 원래 경로로 돌아옴")
            self.mode, self.pose, self.run = "road", None, 0.
            return None
        # 사선 위의 콘: 정지
        ahead = [c for c in self._to_mat(self._see(img))
                 if self._dist(P[i:], c) < .08 and self._dist(self.diag, c) < ON_PATH and
                 0 < (c[0] - cx) * math.cos(th) + (c[1] - cy) * math.sin(th) < .25]
        self.hit = min(self.hit + 1, 4) if ahead else max(self.hit - 1, 0)
        if self.hit >= 3:
            self.cmd = (0., 0.)
            return 0., 0., "정지", "사선 위에 콘"
        a = _wrap(math.atan2(P[j, 1] - y, P[j, 0] - x) - th)
        k = 2 * math.sin(a) / max(float(d[j]), .05) if abs(a) < 1.57 else math.copysign(2 / .05, a)
        if abs(cte) < .04 and abs(head) < .3:       # 좌우 바퀴 차이는 달리면서 맞춘다
            self.bias = max(-.04, min(.04, self.bias - .10 * cte * dt * speed / .18))
        lim = STEER_MAX * speed
        if abs(a) > .35:                            # 크게 꺾을 때는 천천히 가며 더 급하게 돈다
            speed *= .7
        want = max(-lim, min(lim, V_K * speed * k / K_TURN + self.bias))
        self.steer += .5 * (want - self.steer)
        self.cmd = (V_K * speed, K_TURN * (self.steer - self.bias))
        return speed + self.steer, speed - self.steer, "사선 경로", "주행 중"

# ---- auto_drive.py 내장 ----
import os
import glob
import math
import time
import threading

HOLD_SEC = 5.0
BLOCK_TH = 0.5
STEER_GAIN = 0.10      # 실물 기준. 0.2(시뮬·LiveDemo 값)는 실물에서 너무 급하게 꺾임
STEER_TRIM = 0.15      # 목표점 좌우 보정(+ = 오른쪽). 실물이 선의 왼쪽으로 치우쳐 달림
STEER_LIMIT = 0.75     # 조향을 속도의 75% 까지로 제한 (안쪽 바퀴가 멈춰 제자리 회전하지 않게)
STEER_SMOOTH = 0.6     # 새 조향 값의 비중 (1 = 평활 없음)
BLOCK_EVERY = 3        # 막힘 모델은 N 프레임마다 한 번 (조향 처리 속도 확보)
MAX_SPEED = 0.35
CAM_STALL_SEC = 1.0      # 새 카메라 프레임이 이 시간 동안 없으면 정지

# 시뮬레이션 학습 모델(road_sim.pth)용: 조향 = 몸 중심에서 SIM_LOOK 앞의 선까지 원호로 가는 값
SIM_LOOK, SIM_V, SIM_K = 0.13, 0.15, 1.2     # 매트 한 변 = 1, 속도 1 당 전진 / 조향 1 당 회전(rad/s)
SIM_LIMIT = 0.90
LINE_LOST_SEC = 1.0                          # 선이 이 시간 동안 안 보이면 정지 (그 전까지는 마지막 조향 유지)


def clean_line(m):
    """선 마스크(112x112, 0~1)에서 화면 아래(로봇 바로 앞)까지 이어진 선만 남긴다.
    매트 가장자리, 그림자, 멀리 있는 물건을 선으로 잘못 본 조각을 지운다. 선이 없으면 None"""
    import cv2
    import numpy as np
    n, lab, st, _ = cv2.connectedComponentsWithStats((m > .3).astype(np.uint8), connectivity=8)
    big = [j for j in range(1, n) if st[j, 4] >= 60]
    k = [j for j in big if st[j, 1] + st[j, 3] >= 100 and st[j, 3] >= 25] or sorted(big, key=lambda j: -st[j, 4])[:1]
    if not k:
        return None
    return (m * cv2.dilate(np.isin(lab, k).astype(np.uint8), np.ones((3, 3), np.uint8))).astype(np.float32)


def sim_steer(ang, speed, gain, trim):
    """gain 0.125, trim 0.15 가 기준. 속도가 바뀌면 같은 곡선으로 돌도록 조향도 같이 바뀐다"""
    a = max(-1.4, min(1.4, ang + 0.5 * (trim - 0.15)))
    s = SIM_V * speed * 2 * math.sin(a) / SIM_LOOK / SIM_K * max(0.6, min(1.6, gain / 0.125))
    return max(-SIM_LIMIT * speed, min(SIM_LIMIT * speed, s))


def sim_line_net(torch, torchvision, sd, dev, half):
    """선 찾기 LineSegNet (Isaac Sim 에서 학습) -> 선 마스크 -> 조향 MaskSteerNet (가상 화면으로 학습) -> 각도"""
    nn, F = torch.nn, torch.nn.functional

    def cbr(i, o, s=1):
        return nn.Sequential(nn.Conv2d(i, o, 3, s, 1, bias=False), nn.BatchNorm2d(o), nn.ReLU(inplace=True))

    class Seg(nn.Module):
        def __init__(self):
            super(Seg, self).__init__()
            r = torchvision.models.resnet18(pretrained=False)
            self.stem = nn.Sequential(r.conv1, r.bn1, r.relu)
            self.pool, self.l1, self.l2, self.l3 = r.maxpool, r.layer1, r.layer2, r.layer3
            self.d3, self.d2, self.d1 = cbr(256 + 128, 128), cbr(128 + 64, 64), cbr(64 + 64, 32)
            self.head = nn.Conv2d(32, 1, 1)

        def forward(self, x):
            def up(y, z):
                return torch.cat([F.interpolate(y, size=z.shape[-2:], mode="bilinear", align_corners=False), z], 1)
            s = self.stem(x)
            a = self.l1(self.pool(s))
            b = self.l2(a)
            return self.head(self.d1(up(self.d2(up(self.d3(up(self.l3(b), b)), a)), s)))

    class Steer(nn.Module):
        def __init__(self):
            super(Steer, self).__init__()
            self.f = nn.Sequential(cbr(1, 16, 2), cbr(16, 32, 2), cbr(32, 32), cbr(32, 64, 2), cbr(64, 64),
                                   cbr(64, 128, 2), cbr(128, 128, 2))
            self.fc = nn.Sequential(nn.Flatten(), nn.Linear(2048, 128), nn.ReLU(inplace=True), nn.Linear(128, 1))

        def forward(self, m):
            return self.fc(self.f(m))

    seg, steer = Seg(), Steer()
    seg.load_state_dict(sd["seg"])
    steer.load_state_dict(sd["angle"])
    seg, steer = seg.float().to(dev).eval(), steer.float().to(dev).eval()
    if half:
        seg = seg.half()

    def net(x):                                      # 선이 안 보이면 nan
        m = clean_line(torch.sigmoid(seg(x))[0, 0].float().cpu().numpy())
        if m is None:
            return torch.full((1, 1), float("nan"))
        return steer(torch.from_numpy(m)[None, None].to(dev))
    steer(torch.zeros(1, 1, 112, 112, device=dev))   # 첫 계산이 느려서 미리 돌려 둔다
    return net


class AutoDriver(object):
    def __init__(self, set_motors, stop, models, import_jetbot, log=print):
        """set_motors(l, r), stop(): 모터 함수 (Agv 의 lock 을 거친다)
        models: {'main': path, 'side': path or None, 'block': path or None}"""
        self.out = (0.0, 0.0)        # 지금 바퀴에 준 출력 (집기 코드가 달린 거리를 셀 때 쓴다)

        def move(left, right):
            self.out = (left, right)
            set_motors(left, right)

        def halt():
            self.out = (0.0, 0.0)
            stop()
        self.set_motors, self.stop_motors, self.log = move, halt, log
        self.paths = models
        self.import_jetbot = import_jetbot
        self.state = "대기"          # 표시용 상태 문자열
        self.ready = False
        self.error = ""
        self.enabled = False         # 자동 모드 ON
        self.paused = False          # 통신 끊김 / 정지 명령
        self.user_stopped = False    # GUI 정지: 재연결돼도 스스로 출발하지 않음
        self.speed = 0.18
        self.gain = STEER_GAIN
        self.trim = STEER_TRIM
        self.cone = False            # 콘 회피 사용
        self.avoid = None            # DiagDriver (모델 파일이 있을 때)
        self.frame_n = 0
        self.fresh = True
        self.p_block = 0.0
        self.steer = 0.0
        self.route = "-"             # 본선 / 샛길 / 정지
        self.fps = 0.0
        self.hold_until = 0.0
        self._run = True
        self.camera = None
        self.tell = lambda s: None         # 진행 기록을 GUI 로 보내는 함수 (Agv 가 지정)
        self.told = ""
        self.set_tilt = None               # 카메라 각도 맞추는 함수 (Agv 가 지정)
        self.models_ok = False
        self.cam_req = threading.Event()   # 카메라 초기화 요청
        self.cam_done = None               # 초기화 결과 콜백 (ok, 설명)
        self.last_img, self.last_img_t = None, 0.0
        self.line_t = 0.0                  # 마지막으로 선을 본 시각 (시뮬레이션 학습 모델)
        self.lk = threading.Lock()   # 정지 명령과 모터 출력이 엇갈리지 않게
        self.th = threading.Thread(target=self._main, name="auto-drive")
        self.th.daemon = True

    # ------------------------------------------------------------ 외부 제어
    def start(self):
        self.th.start()

    def enable(self, speed, gain=STEER_GAIN, cone=False, trim=STEER_TRIM, keep=False):
        """keep: 집으려고 잠깐 멈췄다가 이어서 달림. 갈림길에서 정한 길을 잊지 않는다"""
        if (not self.enabled or self.paused) and not keep:   # 새로 출발: 위치와 콘 기억을 처음부터 (주행 중 설정 변경이면 유지)
            self.fresh = True
        self.trim = max(-0.4, min(0.4, trim))
        self.gain = max(0.02, min(0.4, gain))
        self.cone = bool(cone)
        self.p_block, self.steer, self.frame_n = 0.0, 0.0, 0
        self.speed = max(0.0, min(MAX_SPEED, speed))
        self.paused = False
        self.user_stopped = False
        self.hold_until = 0.0
        self.last_img, self.last_img_t = None, time.time()
        self.line_t = time.time()
        self.told = "주행 중"
        self.enabled = True

    def tune(self, speed, gain, trim, cone=None):
        """달리는 중에 속도와 조향만 바꾼다 (멈춰 있을 때 불러도 출발하지 않는다)"""
        self.speed, self.gain, self.trim = max(0.0, min(MAX_SPEED, speed)), max(0.02, min(0.4, gain)), max(-0.4, min(0.4, trim))
        if cone is not None:
            self.cone = bool(cone)

    def disable(self):
        with self.lk:
            self.enabled = False
            self.stop_motors()

    def pause(self, why, by_user=False):
        with self.lk:
            if by_user and self.enabled:
                self.user_stopped = True
            if self.enabled and not self.paused:
                self.paused = True
                self.stop_motors()
                self.log("[AUTO] 일시 정지: %s" % why)
                self.tell("주행 멈춤: %s" % why)

    def resume(self):
        """통신 재연결 시 호출. 사용자가 정지시킨 상태면 그대로 멈춰 있는다"""
        if self.enabled and self.paused and not self.user_stopped:
            self.fresh = True
            self.last_img_t = self.line_t = time.time()
            self.paused = False
            self.log("[AUTO] 재개")
            self.tell("주행 다시 시작")

    def reinit_camera(self, on_done):
        """카메라를 닫고 다시 연다 (AutoDriver 스레드에서 실행). 결과는 on_done(ok, 설명).
        반환: 요청을 받지 못하면 사유 문자열, 받았으면 ''"""
        if not self.models_ok:
            return self.error or "AI 모델 로딩 중, 끝난 뒤 다시 시도"
        if self.cam_req.is_set() or not (self.ready or self.error):
            return "카메라 초기화가 이미 진행 중"
        self.disable()
        self.ready = False
        self.cam_done = on_done
        self.cam_req.set()
        return ""

    def close(self):
        self._run = False
        self.stop_motors()

    def status(self):
        if self.error:
            return {"ai_state": "오류: %s" % self.error}
        d = {"ai_state": self.state, "ai_route": self.route, "ai_block": round(self.p_block, 3),
             "ai_steer": round(self.steer, 3), "ai_fps": round(self.fps, 1),
             "ai_gain": round(self.gain, 3), "ai_trim": round(self.trim, 3), "ai_cone": int(self.cone)}
        if self.cone and self.avoid is not None:
            try:                                  # 주행 스레드가 쓰는 값이라 한 번만 읽는다
                a, p, k = self.avoid, self.avoid.pose, self.avoid.known()
                d["ai_pose"] = "" if p is None else "%.3f,%.3f,%.2f" % (p[0], p[1], p[2])
                d["ai_err"] = round(float(a.err), 2)
                d["ai_cones"] = " ".join("%.2f,%.2f" % c for c in k)
            except Exception:
                pass
        return d

    # ------------------------------------------------------------ 모델
    def _load(self):
        import numpy as np
        import torch
        import torchvision
        self.np, self.torch = np, torch
        dev = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self.dev = dev
        half = dev.type == "cuda"

        def load(path):
            sd = torch.load(path, map_location="cpu")
            if "seg" in sd and "angle" in sd:        # 시뮬레이션 학습 2단계 모델 (선 찾기 + 조향)
                return sim_line_net(torch, torchvision, sd, dev, half), "simline"
            if "fc.weight" in sd:
                m = torchvision.models.resnet18(pretrained=False)
                m.fc = torch.nn.Linear(512, int(sd["fc.weight"].shape[0]))
                kind = "resnet"
            elif "classifier.6.weight" in sd:
                m = torchvision.models.alexnet(pretrained=False)
                m.classifier[6] = torch.nn.Linear(m.classifier[6].in_features, int(sd["classifier.6.weight"].shape[0]))
                kind = "alexnet"
            else:
                raise ValueError("알 수 없는 모델 형식: %s" % os.path.basename(path))
            m.load_state_dict({k: v.float() for k, v in sd.items()})
            m = m.to(dev).eval()
            if half and kind == "resnet":
                m = m.half()
            return m, kind

        self.nets = {}
        mp, cp = self.paths.get("map"), self.paths.get("cone")
        if mp and cp and os.path.exists(mp) and os.path.exists(cp):
            try:
                self.avoid = DiagDriver(mp, cp, dev, half, self.log)
                self.avoid.tell = lambda s: self.tell(s)
                self.log("[AUTO] 사선 갈림길: %s + %s" % (os.path.basename(cp), os.path.basename(mp)))
            except Exception as e:
                self.log("[AUTO] 사선 갈림길 준비 실패 -> 막힘이면 정지로 대신: %s" % e)
        for role in ("main",) if self.avoid else ("main", "side", "block"):
            p = self.paths.get(role)
            if p and os.path.exists(p):
                self.nets[role] = load(p)
                self.log("[AUTO] %s 모델: %s (%s)" % (role, os.path.basename(p), self.nets[role][1]))
            elif role == "main":
                raise IOError("직진 모델 없음: %s" % p)
            else:
                self.log("[AUTO] %s 모델 없음 -> %s" % (role, "막힘이면 정지" if role == "side" else "충돌 판단 생략"))
        dt = torch.half if half else torch.float
        self.mean = torch.tensor([0.485, 0.456, 0.406], device=dev, dtype=dt)[:, None, None]
        self.std = torch.tensor([0.229, 0.224, 0.225], device=dev, dtype=dt)[:, None, None]
        self.dt = dt
        self.log("[AUTO] 첫 계산 준비 중")          # JETANK 는 첫 추론이 오래 걸려 출발 전에 미리 돌린다
        with torch.no_grad():
            self.nets["main"][0](self._tensor_bgr(np.full((224, 224, 3), 128, np.uint8)))[0].float().cpu()
            if self.nets["main"][1] == "simline":     # 출발 전에 한 장 계산 시간을 재서 기록한다
                img = np.full((224, 224, 3), 235, np.uint8)
                img[:, 100:125] = 30                  # 세로 검은 선
                for i in range(15):
                    if i == 5:
                        t0 = time.time()
                    a = float(self.nets["main"][0](self._tensor_bgr(img))[0].float().cpu()[0])
                self.log("[AUTO] 시뮬레이션 학습 모델: 한 장 %.0f ms, 시험 화면 각도 %.2f" % ((time.time() - t0) * 100, a))
        if self.avoid is not None:
            self.avoid.warm_up()

    def _tensor_bgr(self, img):
        """시뮬·실물 도로 모델 입력: BGR 그대로 0~1 정규화 (실물 LiveDemo 와 같음)"""
        t = self.torch.from_numpy(img).to(self.dev).permute(2, 0, 1).to(self.dt) / 255.0
        return ((t - self.mean) / self.std)[None]

    def _block_prob(self, img, x_bgr):
        if "block" not in self.nets:
            return 0.0
        net, kind = self.nets["block"]
        if kind == "resnet":
            return float(self.torch.sigmoid(net(x_bgr)[0, 0].float()))
        # JetBot 기본 충돌 회피 AlexNet: RGB, softmax[0] = blocked
        x = self.torch.from_numpy(img[:, :, ::-1].copy()).to(self.dev).permute(2, 0, 1).float() / 255.0
        x = ((x - self.mean.float()) / self.std.float())[None]
        return float(self.torch.softmax(net(x), dim=1)[0, 0])

    # ------------------------------------------------------------ 루프
    def _main(self):
        try:
            self.state = "AI 모델 로딩 중"
            t0 = time.time()
            self._load()
            self.models_ok = True
        except Exception as e:
            self.error = "%s: %s" % (type(e).__name__, e)
            self.log("[AUTO] 준비 실패 -> 자동 모드 사용 불가: %s" % self.error)
            return
        if self._open_camera()[0]:
            self.log("[AUTO] 준비 완료 (%.0f초)" % (time.time() - t0))
        n, tf = 0, time.time()
        while self._run:
            if self.cam_req.is_set():
                res = self._open_camera()
                self.cam_req.clear()
                if self.cam_done:
                    self.cam_done(*res)
                continue
            if not self.ready:           # 카메라 없음: 초기화 요청을 기다린다
                time.sleep(0.05)
                continue
            if not (self.enabled and not self.paused):
                self.route = "-"
                self.state = "일시 정지" if (self.enabled and self.paused) else "준비 완료"
                time.sleep(0.05)
                continue
            try:
                done = self._step()
            except Exception as e:
                self.stop_motors()
                self.enabled = False
                if self.ready:
                    self.error = "주행 오류: %s" % e
                self.log("[AUTO] 주행 오류 -> 정지, 자동 모드 해제: %s" % e)
                self.tell("주행 오류로 멈춤: %s" % e)
                time.sleep(1.0)
                self.error = "" if self.ready else self.error
                continue
            n += 1 if done else 0
            if done and self.state != self.told:      # 멈춘 이유와 다시 출발한 것을 한 번씩만 기록
                self.told = self.state
                self.tell("다시 주행" if self.state == "주행 중" else 
                          "갈림길에서 멈춰 정상 경로에 트래픽콘이 있는지 확인 중" if self.state == "갈림길 확인 중" else "멈춤: %s" % self.state)
            if time.time() - tf >= 1.0:
                self.fps, n, tf = n / (time.time() - tf), 0, time.time()

    def _open_camera(self):
        """카메라를 (다시) 연다. 반환 (성공 여부, 설명)"""
        self.state, self.error, self.ready = "카메라 초기화 중", "", False
        try:
            if self.set_tilt:
                self.set_tilt()
            Camera = self.import_jetbot("Camera")
            if self.camera is not None:
                try:
                    self.camera.stop()
                except Exception as e:
                    self.log("[AUTO] 카메라 닫기 오류(무시): %s" % e)
                self.camera = None
            if hasattr(Camera, "clear_instance"):
                Camera.clear_instance()
            self.camera = Camera.instance(width=224, height=224)
            self.last_img, self.last_img_t = None, time.time()
            self.ready, self.state = True, "준비 완료"
            self.log("[AUTO] 카메라 초기화 성공")
            return True, "카메라 초기화 성공"
        except Exception as e:
            with self.lk:
                self.enabled = False     # 나중에 카메라가 살아나도 스스로 출발하지 않게
                self.stop_motors()
            if not glob.glob("/sys/class/video4linux/video*"):
                self.error = "카메라 센서 미인식 (전원 끄고 케이블 확인 후 재부팅)"
            else:
                self.error = "카메라 열기 실패 (다른 프로그램이 카메라 사용 중인지 확인)"
            self.log("[AUTO] %s: %s" % (self.error, e))
            return False, self.error

    def _step(self):
        img = self.camera.value
        now = time.time()
        if img is not None and img is not self.last_img:
            self.last_img, self.last_img_t = img, now
        elif now - self.last_img_t > CAM_STALL_SEC:   # 멈춘 화면을 보고 계속 달리지 않도록
            self.ready = False
            self.error = "카메라 영상 멈춤 ('카메라 초기화' 를 누르세요)"
            raise RuntimeError("카메라 영상 멈춤")
        else:
            time.sleep(0.005)
            return
        if self.cone and self.avoid is not None:
            if self.fresh:
                self.fresh = False
                self.avoid.reset()
            r = self.avoid.step(self.np.ascontiguousarray(img), now, self.speed)
            if r is not None:        # None 이면 평소처럼 직진 모델이 운전
                self.line_t = now
                left, right, route, state = r
                with self.lk:
                    if not (self.enabled and not self.paused):
                        return
                    self.set_motors(left, right)
                self.route, self.state, self.steer = route, state, (left - right) / 2.0
                return True
        else:
            self.fresh = True        # 껐다 켜면 갈림길부터 다시 찾는다
        with self.torch.no_grad():
            x_bgr = self._tensor_bgr(self.np.ascontiguousarray(img))
            if not self.cone or self.avoid is not None:
                self.p_block = 0.0
            elif self.frame_n % BLOCK_EVERY == 0:
                self.p_block = self._block_prob(img, x_bgr)
            self.frame_n += 1
            now = time.time()
            if self.p_block > BLOCK_TH:
                self.hold_until = now + HOLD_SEC
            avoid = now < self.hold_until
            if avoid and "side" not in self.nets:
                # 샛길 모델이 없으면 막힘 동안 정지
                if self.p_block > BLOCK_TH:
                    with self.lk:
                        self.stop_motors()
                    self.route, self.state, self.steer = "정지", "장애물 앞 정지", 0.0
                    return True
                avoid = False
            net = self.nets["side" if avoid else "main"][0]
            xy = net(x_bgr)[0].float().cpu().numpy()
        if len(xy) == 1:                             # 시뮬레이션 학습 모델: 각도를 바로 낸다
            if math.isfinite(float(xy[0])):
                self.line_t = now
                want = sim_steer(float(xy[0]), self.speed, self.gain, self.trim)
            elif now - self.line_t > LINE_LOST_SEC:
                with self.lk:
                    self.stop_motors()
                self.route, self.state, self.steer = "정지", "선이 안 보임 (선 위에 놓아 주세요)", 0.0
                return True
            else:
                want = self.steer
        else:
            ang = math.atan2(float(xy[0]) + self.trim, (0.5 - float(xy[1])) / 2.0)
            lim = STEER_LIMIT * self.speed
            want = max(-lim, min(lim, ang * self.gain))
        self.steer += STEER_SMOOTH * (want - self.steer)
        left = max(min(self.speed + self.steer, 1.0), 0.0)
        right = max(min(self.speed - self.steer, 1.0), 0.0)
        with self.lk:
            if not (self.enabled and not self.paused):   # 추론 중 정지 명령이 왔으면 모터를 다시 켜지 않음
                return
            self.set_motors(left, right)
        self.route = "샛길(콘 회피)" if avoid else "본선"
        self.state = "주행 중"
        return True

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
            self.pick.start_drive(v[0] / 100, v[1] / 100, v[2] / 100, *(v[3:] + [args.get("colors", ""), args.get("prio", "0") == "1", args.get("cone", "0") == "1"])) if tour or cmd == "drive_pick" else \
            self.pick.start(v[0] / 100, v[1] / 100, v[2] / 100, args.get("aim", "1") != "0")
        if why:
            self.pick_cmd = old
        elif tour:
            self.manual_mode = False
        self.report(cmd, t, 0 if why else 1, why or "%s 시작" % ("자동 모드: 픽앤플레이스%s" % (" + 트래픽콘 우회" if args.get("cone", "0") == "1" else "") if tour else P.CMD_LABELS[cmd]))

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
