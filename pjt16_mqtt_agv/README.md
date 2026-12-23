# PJT16 MQTT 기반 AGV 원격 제어

## 무엇이 실물에서 확인됐나 (2026-12-23 16:20 기준)

| 상태 | 내용 | 위치 |
|---|---|---|
| **실물 확인** | 콘 사선 우회와 픽앤플레이스를 함께 켠 주행: 콘 3번 우회, 세 색 모두 담음 (15:27~15:36, 속도 0.25, 조향 강도 0.13) | 이 브랜치의 `agv/`, `gui/`, `common/`, `jetank_upload/`. 태그 `pjt16-real-both-ok-1223` |
| **실물 확인** | 같은 설정으로 한 번 더: 콘 3번 우회, 세 색 모두 담음 (16:09~16:20) | 위와 같음 |
| **고칠 것** | 16:02 에 시작한 주행은 빨강을 담은 뒤 16:09 에 `IndexError` 로 멈춤. 원인은 아직 모름 | `agv/` |
| **실물 확인** | 콘 우회와 픽앤플레이스를 하나씩 켠 이전 판 (픽앤플레이스 속도 0.20) | 태그 `pjt16-real-ok-1223` |
| **실물 확인 전** | 콘 우회나 픽앤플레이스를 켠 채 속도 0.30~0.35 로 달리기 | 화면에서 고를 수 있음 |

`jetank_upload/agv_client_jetank.py` 는 15:36 에 성공할 때 JETANK 에 있던 파일과 같다(해시 비교).
`work_combo_1223/` 은 합치기 전에 가상으로 시험하던 코드다. 결과는 위 `agv/` 에 들어가 있다.

저장소에 넣지 않은 것: Firebase 키, 주행 녹화와 로그, `backup_*`, venv, node_modules, `jetank_upload/wheels`(paho-mqtt, pytz 를 pip 로 받으면 됨).
아래 글에 나오는 `gui/logs/...`, `backup_...` 는 노트북에만 있다.
모델 `main_v2.pth`, `side_v1.pth`, `block_near.pth` 는 브랜치 `feature/cone-avoidance` 의 `jetank_models/cone_avoidance/` 에 있다.
실물 사진으로 학습한 예비 모델 `road_real.pth`(45MB)는 넣지 않았다. 기본 모델은 `road_sim.pth` 이다.
`work_*` 의 시험 코드에는 노트북 폴더 경로가 그대로 적혀 있어 다른 PC 에서는 경로를 고쳐야 한다.

```
[GUI 원격 제어기 (PC: PySide6 / Rpi5: PySide2)] --agv/command--> [mosquitto @ Rpi5 172.20.10.7:1883] --> [AGV JETANK]
                                               <--agv/sensing--                                      <-- (1초 주기)
                                               <--agv/status (online/offline, LWT)
```

| 폴더 | 내용 |
|---|---|
| `common/protocol.py` | commandData / sensingData 생성·검증, KST 시간(pytz), paho 1.x/2.x 호환 |
| `gui/remote_gui.py` | GUI 원격 제어기. PySide6 우선, 없으면 PySide2 (같은 코드로 이식) |
| `agv/agv_client.py` | JETANK 용 MQTT 클라이언트. jetbot 없으면 시뮬레이션 |
| `broker/pjt16.conf` | Rpi5 `/etc/mosquitto/conf.d/` 에 넣는 브로커 설정 |

## 데이터 규격
- commandData: `{"time", "cmd_string": go|back|left|right|stop|mode_manual|mode_auto, "is_finish": 0, "arg_string": "speed=0.40;duration=1.0"}`
- sensingData: `{"time", "num1", "num2", "is_finish", "manual_mode", "last_cmd", "last_cmd_time", "msg"}`
  - `is_finish=1` + `last_cmd_time` 로 GUI 가 어떤 명령이 수행됐는지 확인

## 실행
PC
```
pip install PySide6 paho-mqtt pytz
python gui/remote_gui.py --broker 172.20.10.7
python agv/agv_client.py --sim          # JETANK 없이 테스트
```
Raspberry Pi5 (실습 보드: Debian 13 trixie, Python 3.13)
- mosquitto 는 이미 설치·실행 중 (`/etc/mosquitto/mosquitto.conf` 에 `port 1883`, `allow_anonymous true`)
- Debian 13 / Python 3.13 에는 PySide2 가 없음 (PySide2 는 Python 3.10 까지 지원). 교안대로 `~/controller/venv` 의 PySide6 사용.
  코드는 PySide6 가 없으면 PySide2 로 자동 전환되므로 Bookworm 이하 + `python3-pyside2.qtwidgets` 환경에서도 그대로 동작.
- Pi 는 인터넷이 막혀 있어 PC 에서 받은 `paho_mqtt-2.2.0-py3-none-any.whl` 을 venv 에 `--no-index` 로 설치
- 한글 글꼴: `~/.local/share/fonts/NanumGothic-*.ttf` (OFL)
```
~/pjt16/run_gui.sh        # ~/pjt16/gui/remote_gui.py --broker localhost 를 Pi 화면(:0)에 띄움
```

JETANK (JetPack 4.5 / JetBot 0.4.0: pip·jetbot 은 도커 컨테이너 안에만 있음)
`jetank_upload/agv_client_jetank.py` 와 `jetank_upload/wheels/` 를 JETANK 홈 폴더에 복사 (MobaXterm / scp)
```
docker exec -it jetbot_jupyter bash     # 필요하면 sudo
cd /workspace                           # = JETANK 홈 폴더
python3 agv_client_jetank.py --broker 172.20.10.7
```
pip 이 없어도 wheels 의 paho-mqtt 를 스스로 풀어서 쓴다. 단일 파일은 `python jetank_upload/build_bundle.py` 로 다시 만든다.

## 요구사항 매핑
- F1601 이동 버튼/WASD -> publish, 버튼 이력과 AGV 수행 확인을 로그에 표시
- F1602 sensingTable·commandTable 최근 15개 유지 (교안과 동일), 800x480 화면
- F1603 Qt 호환 import (`PySide6` -> `PySide2`), `exec`/`exec_`, `QShortcut` 위치 차이 처리
- F1604 종료 시 `gui/logs/sensing_YYYYmmdd_HHMMSS.csv` 저장 (+ 수동 저장 버튼)
- F1605 수동/자동 모드 (자동 모드: 이동 명령 거부, `stop` 은 항상 허용, `auto_step()` 에 자율주행 연결),
  Broker 연결 실패 시 자동 재연결, AGV 3초 무응답 표시, LWT 로 AGV 오프라인 감지,
  통신 끊기면 AGV 즉시 정지, 잘못된 JSON/명령/인자 무시 후 사유 보고

## Cloud Database (Firestore)
- GUI 가 보내는 commandData 는 전부, 수신 sensingData 는 5개마다 1개(`--sensing-every`)를 Firestore 에 업로드
  (컬렉션 `commandData` / `sensingData`, 문서 ID = time). 업로드는 별도 스레드 + 큐, 실패 시 3회 재시도.
- 서비스 계정 키: `--firebase-key 경로` > 환경변수 `PJT16_FIREBASE_KEY` > `pjt16_mqtt_agv/ssafy_embedded.json` > `~/controller/ssafy_embedded.json`
- 키가 없거나 firebase-admin 이 없으면 DB 기능만 꺼지고 GUI 는 그대로 동작 (상단 `● DB:` 표시)
- 키 파일은 절대 Git 에 올리지 말 것

## Web Visualization (Node.js + Vue.js + Chart.js)
```
cd web
npm install
npm start            # Firestore 데이터 (키 필요)  -> http://localhost:3000
npm run mock         # 키 없이 가짜 데이터로 화면 확인
```
- Node 서버가 firebase-admin 으로 Firestore 를 읽어 `/api/sensing`, `/api/commands` 로 제공
- 화면: 최신값 타일, num1·num2 추이(각각 별도 차트), 명령별 횟수, 명령/센싱 표, 3초 자동 갱신, 다크 모드

## 자동 모드 (카메라 AI 도로 주행 + 트래픽콘 회피)
- GUI **자동 모드** 버튼 → `mode_auto` (arg `speed=<자율 속도>`, 기본 0.18, 최대 0.35)
- JETANK `agv/auto_drive.py` (번들에 내장): 직진 `main_v2` + 샛길 `side_v1` + 막힘 `block_near` (resnet18, 시뮬 학습,
  github genius1998/jetank-IsaacSim-simulator `feature/cone-avoidance`). 막힘 확률 > 0.5 → 샛길 모델, 마지막 막힘 후 5초 유지.
  조향 `atan2(x, (0.5-y)/2) * 0.2`. 센싱 데이터에 `ai_state, ai_route, ai_block, ai_steer, ai_fps` 추가.
- 자동 모드에서 정지 버튼/Space = 그 자리 정지(일시 정지), 자동 모드 다시 누르면 재개. Broker 끊김 = 즉시 정지.
- 다른 모델: `--main-model Road_Following/best_steering_model_xy_test.pth` (실물 학습 도로 모델),
  `--side-model ""` (막힘이면 정지), `--block-model Collision_Avoidance/best_model.pth` (JetBot AlexNet 자동 판별).
- **아직 실물 미검증** (2026-12-22 기준). 처음엔 바퀴 띄우고 GUI 의 AI 상태로 판단부터 확인.

### JETANK 배포
```
scp jetank_upload/agv_client_jetank.py jetbot@172.20.10.9:pjt16/
scp -r jetank_upload/models jetbot@172.20.10.9:pjt16/          # 약 135MB (~/pjt16/models/*.pth)
ssh jetbot@172.20.10.9
docker exec jetbot_jupyter pkill -f agv_client_jetank.py
docker exec -d -w /workspace/pjt16 jetbot_jupyter sh -c "python3 -u agv_client_jetank.py --broker 172.20.10.7 > agv.log 2>&1"
tail -f ~/pjt16/agv.log     # "[AUTO] 준비 완료" 가 나오면 자동 모드 사용 가능
```
JETANK 에는 이미 `~/pjt16/` (wheels, _vendor, 이전 번들) 이 있음. 번들은 `python jetank_upload/build_bundle.py` 로 다시 만듦.

## 새 PC 세팅 시 빠진 파일 (zip 에 넣지 않음)
| 파일 | 넣을 위치 | 구하는 곳 |
|---|---|---|
| `ssafy_embedded.json` (Firebase 서비스 키) | 이 폴더 바로 아래 | 라즈베리파이 `~/controller/ssafy_embedded.json` 에서 복사, 또는 Firebase 콘솔에서 새 키 발급 |
| SSH 키 | `~/.ssh/` | 새로 만들고 JETANK(`jetbot`)·라즈베리파이(`pi`) 의 `~/.ssh/authorized_keys` 에 등록 |
| `web/node_modules` | `web/` | `cd web && npm install` |
| Python 패키지 | - | `pip install PySide6 paho-mqtt pytz firebase-admin` |

PC 에서 실행: `run_gui_pc.bat` (GUI, Firestore 업로드는 라즈베리파이 GUI 가 담당해서 `--no-db`), `run_web.bat` (웹 대시보드).
`run_gui_pc.bat` 은 `py -3.12` 를 씀: 새 PC 의 Python 버전에 맞게 고칠 것.

## 노트북 (2026-12-22)
- Python 3.11 venv: `venv/` (PySide6, paho-mqtt, pytz). GUI: `run_gui_pc.bat [브로커IP]` (IP 는 GUI 화면에서도 변경 가능)
- JETANK 배포: `powershell -ExecutionPolicy Bypass -File deploy_jetank.ps1 -Jetank <IP> -Broker <IP>` (모델이 이미 있으면 `-SkipModels`)
- 수정: GUI 에서 정지한 자동 주행은 Broker 가 재연결돼도 스스로 출발하지 않음 (`user_stopped`). 통신 끊김으로 멈춘 경우는 전처럼 재연결 시 재개.
- 추가: JETANK 가 보낸 센싱 데이터가 Broker 에서 2.5초 동안 안 돌아오면 스스로 정지 (`LINK_TIMEOUT`). 통신이 돌아오면 자동 주행은 재개, GUI 로 정지한 경우는 계속 정지. 노트북에서 가상 로봇으로 확인, 실물 미확인.
- 라즈베리파이 없이 테스트: `run_laptop_broker.bat` (노트북 mosquitto + GUI). JETANK 는 `--broker <노트북 Wi-Fi IP>` 로 실행. 인증이 없으니 본인 핫스팟에서만 사용.
- 추가: GUI **카메라 초기화** 버튼 (`camera_init`). JETANK 를 정지·수동 모드로 바꾸고 카메라를 닫았다가 다시 연다. 부팅 때 센서가 미인식(`/dev/video*` 없음)이면 해결 안 됨 → 전원 끄고 케이블 재장착. 자동 주행 중 카메라 프레임이 1초 이상 멈추면 정지.
- 변경 (2026-12-22): 직진 모델을 실물 사진 학습 모델 `models/road_real.pth` (= best_steering_model_xy_test.pth)로 교체. 실물 사진 187장 비교에서 시뮬 모델 main_v2 는 좌우 방향 54/121, road_real 은 121/121 (단, road_real 은 이 사진들로 학습함). 샛길 모델은 꺼서 막힘이면 정지 (`--side-model models/side_v1.pth` 로 켬).
- 카메라를 열 때 서보 5번을 -30도로 맞춤 (`--cam-angle`, `--no-cam-tilt`). GUI **카메라** 탭에 화면 표시 (`agv/camera`, JPEG 약 2fps).
- 조향 조정 (2026-12-22): `mode_auto` 인자 `speed=0.18;gain=0.12;cone=0`. GUI **조향 강도**(gain)와 **콘 감지**(cone)로 바꾸며, 주행 중 바꾸면 바로 적용. 조향은 속도의 75% 로 제한하고 평활(0.6)함. 콘 감지는 실물 오감지(노란 갈림길, 콘 없음, 확률 약 0.55) 때문에 기본 꺼짐.
- 좌우 보정 (`trim`, 기본 +0.10): 직선에서 선의 왼쪽으로 치우치면 올리고 오른쪽이면 내림. `mode_auto` 인자 `trim=0.10`.

## 사선 우회 (노란 갈림길, 2026-12-22 추가, 14:37 수정판은 실물 주행 확인 전)
- GUI 의 "사선 우회" 를 켜고 자동 모드로 달리면 노란 칸 앞에서 약 1초 멈춰 정상 경로(노랑 -> 모서리 -> 주황)에 콘이 있는지 봅니다.
  콘이 있으면 사선 길, 없으면 정상 경로로 갑니다. 두 길 다 막혔거나 바로 앞에 콘이 있으면 멈춥니다.
- 코드 `agv/diag_route.py`, 모델 `cone_real.pth`, 지도 `diag_map.npz`. 시험 `work_cone_1222/diag_sim.py`(가상), `diag_replay.py`(녹화 화면).
- 사선에서는 콘에 닿지 않게 테이프 왼쪽으로 매트 폭의 7% 정도 붙어서 갑니다 (`SHIFT`).
- 바꾸기 전 파일은 `backup_1222/before_diag/`.
- 14:21~14:33 실물 주행(`gui/logs/diag_142144`)에서 찾은 문제와 수정: 사선 중간에서 위치 추적이 제자리에 머묾 -> 주기적으로 다시 찾음, 합류 뒤 모서리에서 매트 이탈 -> 모서리를 돈 다음 도로 모델에 넘김, 다른 곳을 갈림길로 착각 -> 코스 전체와 비교, 흐린 콘 놓침 -> 멈춰서 볼 때 기준을 낮춤.
- 가상 주행(수정판): 사선 우회 때 콘과 간격 3.1cm 이상. 속도 0.30 에서는 정상 경로 주행 중 매트 밖으로 끝난 경우가 있어 0.18/0.10/0.15 권장. 녹화 재생은 `work_cone_1222/replay2.py`.

## 콘 인식 박스 (2026-12-22 15:04 적용)
- 자동 모드에서 "사선 우회" 를 켜면 GUI 카메라 탭에 콘 박스, 확률, 지금 가는 길이 나옵니다. 빨강 = 정상 경로를 막는 콘, 주황 = 그 밖의 콘.
- 주행 판단에 쓴 그 화면과 인식 결과를 그대로 보냅니다 (`DiagDriver.view`, 카메라 JPEG 뒤에 `protocol.pack_boxes`). 콘 바닥 위치와 확률이 인식 값이고 박스 크기는 콘 크기(`BOX_R`, `BOX_H`)로 계산합니다.
- 바꾸기 전 파일: 노트북 `backup_1222/before_box/`, JETANK `agv_client_jetank.before_box.py`, 라즈베리파이 `remote_gui.before_box.py`, `protocol.before_box.py`.

## 시뮬레이션 학습 주행 모델 (2026-12-23)

- 주행 모델을 `models/road_sim.pth` 로 교체. 선 찾기(LineSegNet, Isaac Sim 학습)와 조향(MaskSteerNet, 실물 카메라 각도로 만든 가상 화면으로 학습) 2단계. 실물 사진은 학습에 쓰지 않음 (카메라 각도와 매트 선 위치는 실물에서 잰 값).
- 화면 아래까지 이어진 선만 남겨 매트 가장자리와 그림자를 걸러 냄. 선이 1초 넘게 안 보이면 정지. JETANK 에서 한 장 118 ms.
- 실물 주행(09:39~09:46, 속도 0.18 / 0.30): 본선 화면 851장에서 선과의 거리 중앙 약 1.2 cm, 최대 약 4.8 cm (매트 한 변 1 m 로 봄). 기록 `gui/logs/sim_093828`.
- 모델 바꾸기: `bash jetank_upload/set_drive_model.sh road_real.pth` (또는 `road_sim.pth`) 다음 `bash work_pick_1222/start_fresh.sh`.
- 학습과 시험 코드 `work_sim_1223/`: `train.py`(학습), `drive.py`(가상 주행), `cmp.py`(녹화 화면 비교), `track.py`(실물 주행 분석).

## 화면 개편 (2026-12-23)

- **수동 모드**는 직접 조종, **자동 모드**는 할 일을 고르고 `출발` 을 눌러야 달린다. 트래픽콘 우회와 픽앤플레이스를 각각 켜고 끄며, 둘 다 끄면 라인 트레이싱만 한다. 둘을 같이 켤 수 있다 (`mode_auto` 인자 `cone=1;pick=1`).
- `mode_auto` 인자에 `pick=1;prio=0|1;colors=blue,red` 추가. `prio=1` 이면 적은 순서대로 옮기고, 한 바퀴 돌아도 없으면 다음 색으로 넘어간다.
- 토픽 `agv/event`: JETANK 가 한 일(콘 인식, 우회 결정, 큐브 집음 등)을 보내면 GUI 로그 창과 `gui/logs/log_*.txt` 에 남는다.
- 화면과 JETANK 프로그램은 함께 올린다: `bash work_ui_1223/deploy_ui.sh`, 되돌리기 `bash work_ui_1223/revert_ui.sh`. JETANK 프로그램이 옛것이면(`agv_ver`) 출발 버튼이 막힌다.
