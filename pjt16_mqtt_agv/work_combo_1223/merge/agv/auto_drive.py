# -*- coding: utf-8 -*-
"""자동 모드: 카메라 AI 로 도로 주행 + 트래픽콘 회피 (JETANK 실물용, Python 3.6)

구조는 시뮬레이터(jetank-IsaacSim-simulator, feature/cone-avoidance)에서 검증한 것과 같다.
  직진 모델  main  : resnet18 -> (x, y)   본선 따라가기
  샛길 모델  side  : resnet18 -> (x, y)   콘을 피해 샛길로 갔다가 본선 합류
  막힘 모델  block : resnet18 -> 1 (sigmoid = 지금 꺾지 않으면 콘에 부딪힐 확률)
  규칙: 막힘 확률 > 0.5 -> 샛길 모델, 마지막 막힘 후 HOLD_SEC 초 유지 -> 직진 모델 복귀
  조향: angle = atan2(x, (0.5 - y) / 2), steering = 0.2 * angle  (실물 LiveDemo 와 같은 식)

샛길 모델이 없으면 막힘일 때 정지한다 (실물 LiveDemo_road_collision 의 '정지' 방식).
(2026-12-22) 실물: models/ 에 cone_real.pth 와 diag_map.npz 가 있으면 위 샛길/막힘 모델 대신 diag_route.py 를 쓴다.
노란 갈림길에서 정상 경로에 콘이 있으면 사선 길, 없으면 정상 경로(직진 모델).
막힘 모델에 JetBot 기본 충돌 회피 AlexNet(best_model.pth)을 줘도 된다 (자동 판별).

안전: 추론 오류, 카메라 오류, 통신 끊김(pause), GUI 정지 명령 -> 즉시 모터 정지.
"""
import os
import glob
import math
import time
import threading
from diag_route import DiagDriver  # noqa: E402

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
