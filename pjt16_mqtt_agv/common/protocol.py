# -*- coding: utf-8 -*-
"""PJT16 MQTT 통신 규격 (GUI 원격 제어기 <-> AGV 공용)

- commandData  : GUI -> AGV  (topic: agv/command)
- sensingData  : AGV -> GUI  (topic: agv/sensing)

PC(Python 3.12), Raspberry Pi5(Python 3.11), JETANK(Python 3.6) 모두에서
동작하도록 f-string 이외의 최신 문법은 쓰지 않는다.
"""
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

AGV_VER = 3                    # JETANK 프로그램 판 번호. GUI 는 이보다 낮으면 자동 출발을 막는다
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
