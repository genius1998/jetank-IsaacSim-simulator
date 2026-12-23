# JETANK Isaac Sim Simulator

> 시뮬레이터 설치와 사용 설명서입니다. 실물 JETANK 를 포함한 전체 소개는 [README](../README.md) 에 있습니다.

Jetson Nano 기반 **Waveshare JETANK** 로봇(궤도 차체 + 4축 팔 + 그리퍼 + 160° 어안 카메라)을 **NVIDIA Isaac Sim 5.1** 에서 그대로 굴려 보는 시뮬레이터입니다.
실물 없이도 브라우저에서 조종하고, 데이터를 모으고, 모델을 학습시켜 자율주행(도로 따라가기)과 충돌 회피를 시험할 수 있습니다.

![Isaac Sim 의 JETANK](media/isaac_laptop_main.jpg)

| 여러 시점 (기본·위·자유 카메라·그리퍼) | 로봇 카메라 (224×224, 160° 어안) |
|---|---|
| ![views](media/free_camera_test.jpg) | ![fisheye](media/camera_fisheye_224.png) |

## 브랜치(`feature/real-env-disturb`)에서 추가된 것

`feature/lighting-robust` 위에, **실제 환경 방해 요소 속 자율주행 평가**를 더했습니다 (추가 학습 없음) → 자세히: [docs/REAL_ENV_DISTURB.md](REAL_ENV_DISTURB.md)

매트 빛 반사, 접힌 자국, 주름·들뜸, 먼지·얼룩·검은 신발 자국, 매트 밖 물건과 검은 케이블, 그 그림자, 지나가는 사람의 큰 그림자를 **한꺼번에** 넣은 환경에서
조명 강건 모델(선 검출 + 조향)이 **두 바퀴를 완주**했습니다 (평균 이탈 0.46 cm, 최대 1.7 cm, 방해 요소 없을 때와 같은 수준).

![모든 방해 요소를 넣은 환경에서 주행 (오른쪽 패널 위: 로봇 카메라, 아래: 선 검출)](media/disturb_all.gif)

- 전체 영상 (두 바퀴): [docs/media/disturb_all_2laps.mp4](media/disturb_all_2laps.mp4)
- 실행: `powershell -ExecutionPolicy Bypass -File .\run_disturb.ps1 -Record videos\disturb.mp4`

![주요 장면: 사람 그림자가 매트를 가로질러도 선 검출에는 선만 남음](media/disturb_frames.jpg)

## 이전 브랜치(`feature/lighting-robust`)에서 추가된 것

`feature/real-robot-sim` 위에, **조명이 바뀌어도 달리는 도로 자율주행 (선 검출 + 조향 분리)** 을 더했습니다 → [14장](#14-조명이-바뀌어도-달리는-도로-자율주행-선-검출--조향-분리), 자세히: [docs/LIGHTING_ROBUST.md](LIGHTING_ROBUST.md)

- 조명 7종(기본·밝음·어두움·노란빛·푸른빛·낮은 해·스포트라이트) 모두 두 바퀴 완주, 평균 이탈 0.45~0.50 cm (기존 모델은 2/7)
- 실행: `powershell -ExecutionPolicy Bypass -File .\run_linemask.ps1 -Light dim`

### 같은 조명, 전후 비교 (왼쪽: 기존 sim3 → 이탈 / 오른쪽: 선 검출 + 조향 → 완주)

**어두운 조명** (기존: 34초부터 이탈, 최종: 평균 0.47 cm 완주)

![어두운 조명 전후 비교](media/lighting_compare_dim.gif)

**낮은 해 · 긴 그림자** (기존: 31초 이탈, 최종: 평균 0.50 cm 완주)

![낮은 해 전후 비교](media/lighting_compare_low_sun.gif)

원본 영상: [어두움](media/lighting_compare_dim.mp4) · [낮은 해](media/lighting_compare_low_sun.mp4) · [스포트라이트](media/lighting_compare_spot.mp4) · [최종 모델 조명 7종 합본](media/lighting_7lights_3x.mp4)

### 마지막 원인: 로봇 팔 그림자를 선으로 검출

왼쪽 아래 코너(39~42초)에서 로봇 팔 그림자가 카메라 왼쪽에 드리웁니다. 각 칸의 왼쪽은 카메라, 오른쪽은 1단계가 검출한 선입니다.

- **위 (수정 전)**: 진짜 선(오른쪽) 말고 **왼쪽에 흰 조각**이 생깁니다. 그림자를 선으로 검출한 것이고, 조향이 좌우로 흔들려 매트 밖으로 나갔습니다.
- **아래 (그림자 장면을 정답과 함께 넣어 다시 학습)**: 같은 그림자가 카메라에 있어도 **진짜 선만** 검출하고, 코너를 제때 꺾습니다.

![그림자 오인 전후 비교](media/lighting_shadow_evidence.jpg)

## 브랜치(`feature/cube-sorting`)에서 추가된 것

`feature/real-robot-sim`(실물 근사 화면·물리) 위에, **색상 큐브 분류 미션**을 더했습니다 → 자세히: [docs/CUBE_SORTING.md](CUBE_SORTING.md)

![색상 큐브 분류](media/cube_sorting.gif)

- 선 따라 주행(첫 실물 모델) → 224×224 어안 영상에서 빨강/초록/파랑 큐브(3 cm) 검출 → 바닥 역투영으로 위치 추정 → 오도메트리로 옆에 왔을 때 정지
  → 팔(=팔 회전대에 붙은 카메라)을 돌려 다시 보고 위치 보정 → IK 로 집기 → 같은 색 수거함(3개)에 넣기
- 결과: 위치 추정 오차 0.2~1.2 cm, 두 가지 배치(seed 3, seed 5) 모두 3개 다 맞는 통에 분류
- 주행 중 팔은 실물 주행 영상과 같은 home 자세(서보 0°, 그리퍼 열림), 집기·넣기 때만 움직임
- 실행: `powershell -ExecutionPolicy Bypass -File .\run_cube_sorting.ps1 -Record videos\cube_sorting.mp4`

## 이전 브랜치(`feature/real-robot-sim`)에서 추가된 것

`feature/cone-avoidance` 위에, **실물 JETANK 와 비슷한 화면·물리 설정**을 더했습니다 → [13장](#13-실물-jetank-와-비슷한-화면물리), 자세히: [docs/REAL_ROBOT_SIM.md](REAL_ROBOT_SIM.md)

![실물처럼 맞춘 시뮬에서 첫 실물 모델 주행](media/real_like_first_model.gif)

- 기준: 실물 사진으로 학습한 첫 모델(`best_steering_model_xy_test.pth`)을 그대로 넣었을 때 실물 영상처럼 도는가
- 결과: 기존 시뮬 평균 이탈 16 cm (선을 거의 못 읽음) → **4.8 cm, 속도 0.15 에서 한 바퀴 완주**, 0.25 에서 더 흔들림 (실물과 같은 경향)
- 실행: `powershell -ExecutionPolicy Bypass -File .\run_real_like.ps1 -Record videos\real_like.mp4`

## 그 이전 브랜치(`feature/cone-avoidance`)에서 추가된 것

| 도로 자율주행 (평균 이탈 17 cm → **0.7 cm**) | 트래픽콘 회피 + 자율주행 (**24바퀴 콘 충돌 0**) |
|---|---|
| ![road](media/road_following.gif) | ![cone](media/cone_avoidance.gif) |

- **도로 자율주행 개선**: 시뮬레이터 안에서 자동 라벨링으로 데이터를 모아 다시 학습. 기존 실물 모델 평균 이탈 17 cm → 0.73 cm (최대 1.97 cm, 3~4바퀴 완주) → [10장](#10-도로-자율주행-개선-시뮬레이터에서-자동-라벨링학습)
- **트래픽콘 회피**: 매트의 갈림 3곳에서 직진 경로에 콘이 있으면 샛길로 피하고 없으면 직진. 직진 모델 + 샛길 모델 + 충돌 감지 모델 + 전환 규칙 → [11장](#11-트래픽콘-회피--자율주행)
- **물리 버그 수정**: 바퀴 마찰 결합 방식 때문에 지시한 회전의 약 1/4 만 실제로 돌던 문제 (모든 시나리오에 적용)
- 학습된 모델 4개를 레포에 포함 (`jetank_models/road_following/`, `jetank_models/cone_avoidance/`)
- 자세한 시행착오: [docs/ROAD_FOLLOWING.md](ROAD_FOLLOWING.md), [docs/CONE_AVOIDANCE.md](CONE_AVOIDANCE.md)

## 주요 기능

- **웹 조종 UI** (`http://127.0.0.1:8899`, 비밀번호 로그인): 실물 `jetank_control.py` 와 같은 키 배치, 0.7초 입력이 끊기면 자동 정지(데드맨)
- **데이터 수집**: 로봇 카메라 영상을 클릭해 목표점 저장(도로 주행용), 막힘/열림 저장(충돌 회피용), 갤러리·삭제·zip 내보내기, 센서 노이즈
- **학습**: 도로 따라가기 ResNet18 (x, y 회귀), 충돌 회피 AlexNet (blocked/free 분류). 웹 UI 에서 버튼으로 실행
- **추론 주행**: `.pth` 를 올려서 도로 / 충돌 / 도로+충돌 모드로 주행 (실물 LiveDemo 노트북과 같은 슬라이더)
- **그리퍼 IK**: 차체 기준 좌표(mm)로 그리퍼 이동, 도달 가능 여부 표시
- **시점**: 기본 · 뒤따라가기 · 위 · 옆 · 자유 회전(끌기/휠로 회전·이동·확대) · 그리퍼 · 로봇 카메라, 로봇 카메라 켜기/끄기
- **장면 도구**: 상자·원기둥·원뿔·사람(1.7 m) 장애물 추가/이동/삭제, 조명 프리셋(기본·어둡게·강한 옆빛·밤+전조등), 해 세기·고도·방위, 그림자, 바닥 7종
- **실물 코드 호환**: `from sim_shim import TTLServo, Robot` 으로 import 만 바꾸면 기존 실물 코드가 시뮬레이터를 움직입니다
- **스크립트 시나리오**: 학습 모델로 도로 자율주행(`road`), 큐브 집어 옮기기(`pick`), MP4 녹화
- **Gazebo 판**(ROS 2 Humble + Gazebo Fortress)도 같은 로봇·매트로 함께 들어 있습니다

## 폴더 구조

```
jetank-IsaacSim-simulator/
├─ jetank_isaac/              Isaac Sim 장면 + 웹 조종/학습 서버
│   ├─ jetank_isaac.py         진입점 (--scenario teleop | road | pick)
│   ├─ teleop_server.py        웹 서버 (127.0.0.1 전용, 비밀번호 로그인)
│   ├─ teleop_page.html        웹 UI
│   ├─ teleop_data.py          데이터 수집·갤러리·내보내기
│   ├─ teleop_learn.py         학습 실행·추론 주행
│   ├─ teleop_train.py         학습 스크립트 (별도 프로세스)
│   ├─ teleop_arm.py           그리퍼 IK
│   ├─ teleop_scene.py         시점·조명·바닥·장애물
│   ├─ sim_shim.py             실물 코드 호환 층 (TTLServo, Robot)
│   ├─ sim_road_tools.py       도로 주행: 도면 선 경로, 전문가 조향(pure pursuit), 어안 투영 라벨
│   ├─ sim_route_tools.py      갈림 3곳 경로 그래프 (세그먼트 + 갈림 규칙), 콘 막힘 판정
│   ├─ sim_route_mode.py       콘 회피 모드: 수집·DAgger·평가·전환 규칙
│   ├─ sim_sort_mode.py        색상 큐브 분류 미션: 색 검출·역투영·오도메트리·IK 집기 상태머신
│   ├─ sim_cone.py             미니 트래픽콘 (주황 + 흰 반사띠 + 받침, 강체)
│   ├─ train_road_sim.py       도로 주행 모델 학습 (시뮬 데이터)
│   ├─ train_split.py          직진 / 샛길 / 충돌 감지 모델 학습
│   ├─ train_route_sim.py, relabel_route_y.py   (실험용: 모델 1개 방식, 라벨 보정)
│   └─ *_test.py, teleop_latency.py, collision_dump.py   점검 스크립트
├─ jetank_gazebo/jetank_gazebo/  ROS 2 패키지 (URDF, STL 메시, 매트 텍스처, 공용 파이썬 로직)
├─ jetank_models/             학습 모델(.pth)
│   ├─ road_following/         시뮬에서 학습한 도로 주행 모델 (평균 0.73 cm)
│   └─ cone_avoidance/         직진 / 샛길 / 충돌 감지 모델
├─ docs/                      ROAD_FOLLOWING.md, CONE_AVOIDANCE.md (시행착오 기록), media/ (이미지·영상)
├─ real_robot/                실물 JETANK(Jetson Nano)용 노트북·제어 코드
├─ docs/media/                README 이미지
├─ install_windows.ps1        설치 스크립트
├─ run_teleop.ps1             웹 조종 실행
├─ run_cone_avoidance.ps1     트래픽콘 회피 평가 / 녹화
├─ download_model.ps1         학습 모델 다운로드
└─ requirements-*.txt
```

Isaac 쪽은 Gazebo 패키지의 URDF·메시·매트 텍스처와 파이썬 로직(IK, 어안 변환, 도로 주행 추론)을 그대로 가져다 씁니다. 그래서 `jetank_gazebo/` 폴더도 꼭 함께 있어야 합니다.

---

## 1. 요구 사항

| 항목 | 내용 |
|---|---|
| OS | Windows 10/11 64bit (검증 환경). Isaac Sim pip 판은 Linux 에서도 동작하지만 이 레포의 스크립트는 PowerShell 기준입니다 |
| GPU | NVIDIA RTX. RTX 4090 에서 검증, RTX 4050 노트북(6 GB)에서도 `-Light` 모드로 약 21 fps |
| 드라이버 | 최신 NVIDIA 드라이버 (검증: 610.88) |
| Python | **3.11 64bit** (Isaac Sim 5.1 pip 판은 3.11 전용). `py -3.11 --version` 으로 확인 |
| 디스크 / RAM | 여유 30 GB 이상 / 16 GB 이상 (32 GB 권장, Isaac 프로세스만 약 5.6 GB) |
| 기타 | git, 인터넷 (첫 설치 때 Isaac Sim 패키지 수 GB 다운로드) |

> 노트북이라면 전원을 연결하고 Windows 전원 모드를 '최고 성능'으로 두세요.

## 2. 설치 (Windows)

### 2-1. 긴 경로 허용 (한 번만, 관리자 PowerShell)

Isaac Sim 은 경로가 아주 긴 파일이 많아서 이것을 켜지 않으면 설치가 실패합니다.

```powershell
Set-ItemProperty HKLM:\SYSTEM\CurrentControlSet\Control\FileSystem LongPathsEnabled 1
```

### 2-2. 레포 받기

```powershell
cd $env:USERPROFILE
git clone https://github.com/genius1998/jetank-IsaacSim-simulator.git
cd jetank-IsaacSim-simulator
```

> 경로를 짧게 두는 것이 좋습니다 (예: `C:\Users\<이름>\jetank-IsaacSim-simulator`). 한글·공백이 들어간 경로는 피하세요.

### 2-3. 설치 스크립트 실행 (일반 PowerShell)

```powershell
powershell -ExecutionPolicy Bypass -File .\install_windows.ps1            # Isaac Sim + OpenCV 등
powershell -ExecutionPolicy Bypass -File .\install_windows.ps1 -WithTorch # + PyTorch(CUDA 12.8): 학습·추론까지 쓸 때
```

스크립트가 하는 일 (직접 해도 됩니다):

```powershell
py -3.11 -m venv $env:USERPROFILE\isaacsim_venv
$py = "$env:USERPROFILE\isaacsim_venv\Scripts\python.exe"
& $py -m pip install --upgrade pip
& $py -m pip install -r requirements-isaac.txt --extra-index-url https://pypi.nvidia.com
& $py -m pip install -r requirements-torch-cu128.txt --index-url https://download.pytorch.org/whl/cu128   # 선택
```

가상환경은 `%USERPROFILE%\isaacsim_venv` 에 만들어집니다. 마지막에 `설치 확인 OK` 가 나오면 성공입니다.
검증된 버전: isaacsim 5.1.0.0, numpy 1.26.0, torch 2.7.0 / torchvision 0.22.0 (cu128), opencv-python-headless 4.11.0.86, scipy 1.15.3, trimesh 4.5.1.

### 2-4. (선택) 학습된 도로 주행 모델 받기

```powershell
powershell -ExecutionPolicy Bypass -File .\download_model.ps1
```

`jetank_models\best_steering_model_xy_test.pth` (42.7 MB) 가 저장되고, 웹 UI 에서 고를 수 있도록 `jetank_isaac\models\` 에도 복사됩니다. 자세한 내용은 [jetank_models/README.md](../jetank_models/README.md).
웹 조종만 할 거라면 필요 없습니다.

### 2-5. NVIDIA Isaac Sim EULA

Isaac Sim 은 처음 실행할 때 NVIDIA 소프트웨어 라이선스(EULA) 동의를 요구합니다. 실행 스크립트(`run_teleop.ps1`)는 `OMNI_KIT_ACCEPT_EULA=YES` 를 설정해서 이 질문을 건너뜁니다.
**[NVIDIA Isaac Sim EULA](https://docs.isaacsim.omniverse.nvidia.com/latest/common/NVIDIA_Omniverse_License_Agreement.html) 를 읽고 동의하는 경우에만** 실행하세요.

---

## 3. 실행: 웹으로 조종하기

```powershell
powershell -ExecutionPolicy Bypass -File .\run_teleop.ps1          # 기본: 3인칭 1280x720 + 로봇 카메라
powershell -ExecutionPolicy Bypass -File .\run_teleop.ps1 -Light   # 가볍게: 3인칭 640x360, 로봇 카메라 끔 (저사양 GPU)
powershell -ExecutionPolicy Bypass -File .\run_teleop.ps1 -Port 8900
```

1. 콘솔에 로그가 멈추고 서버가 뜰 때까지 기다립니다. **첫 실행은 셰이더 준비로 몇 분** 걸릴 수 있습니다.
2. 브라우저에서 **http://127.0.0.1:8899** 를 엽니다.
3. 비밀번호는 첫 실행 때 자동으로 만들어지는 `jetank_isaac\teleop_password.txt` 에 있습니다 (git 에는 올라가지 않음).
4. 끄기: 콘솔에서 `Ctrl+C`.

창 없이(headless) 돌고, 화면은 웹 UI 로 스트리밍됩니다. 웹 서버는 `127.0.0.1` 에만 열리므로 같은 PC 에서만 접속할 수 있습니다.

### 키 조작 (실물 `jetank_control.py` 와 같음)

| 키 | 동작 |
|---|---|
| W / S / A / D, 방향키 | 전진 / 후진 / 좌회전 / 우회전 |
| Q / E | 팔 회전 (서보 ID1) |
| R / F | 어깨 (ID2) |
| T / G | 팔꿈치 (ID3) |
| Z / X | 그리퍼 닫기 / 열기 (ID4) |
| Y / H | 카메라 틸트 (ID5) |
| Shift + 키 | 미세 조작 |
| P | HOME 자세 (5°/s 로 천천히) |
| Space | 정지 |
| Backspace | 처음 위치로 리셋 |
| 0 | 그 자리에서 똑바로 세우기 |

0.7초 동안 입력이 없으면 자동으로 멈춥니다.

### 성능 참고 (RTX 4090 실측)

| 설정 | Isaac VRAM | 시뮬 fps |
|---|---|---|
| 기본 (1280x720 + 로봇 카메라) | 약 3.0 GB | 약 27~28 |
| `-Light` (640x360, 로봇 카메라 끔) | 약 2.6 GB | 30 |

RTX 4050 노트북(6 GB)에서는 `-Light` 로 약 21 fps. 더 낮추려면 `jetank_isaac.py` 에 `--main_res 480 270` 을 직접 주세요.

---

## 4. 웹 UI 로 데이터 수집 → 학습 → 자율주행

실물 JetBot/JETANK 의 `Road_Following`, `Collision_Avoidance` 과정을 시뮬레이터 안에서 똑같이 할 수 있습니다.

### 4-1. 데이터 수집
- **도로 주행**: 로봇 카메라(224×224, 160° 어안) 화면에서 로봇이 가야 할 지점을 클릭 → `Enter` 로 저장.
  파일은 `jetank_isaac\datasets\dataset_xy_test\xy_<x>_<y>_<uuid>.jpg` (x, y 는 `값*50+50`, 실물 노트북과 같은 형식).
- **충돌 회피**: `B` = 막힘(blocked), `N` = 열림(free). `jetank_isaac\datasets\dataset\blocked|free\` 에 저장.
- 갤러리에서 확인·삭제, zip 으로 내보내기 가능. 센서 노이즈 슬라이더로 실제 카메라처럼 흐리게 할 수 있습니다.
- 장면 도구로 장애물·조명·바닥을 바꿔 가며 모으면 실물에 더 잘 일반화됩니다.

### 4-2. 학습
웹 UI 의 학습 버튼을 누르면 별도 프로세스로 학습합니다.

| 종류 | 모델 | 설정 | 결과 파일 |
|---|---|---|---|
| 도로 주행 | ResNet18 (ImageNet 사전학습), fc → 2 출력 | MSE, Adam, batch 8, 기본 70 epoch, ColorJitter + 좌우반전 | `jetank_isaac\models\best_steering_model_xy.pth` |
| 충돌 회피 | AlexNet (사전학습), classifier[6] → 2 클래스 | SGD lr 0.001 momentum 0.9, batch 8, 기본 30 epoch | `jetank_isaac\models\best_model.pth` |

학습에 쓰는 파이썬은 다음 순서로 고릅니다.
1. 환경변수 `JETANK_TRAIN_PY` 가 있으면 그 파이썬
2. WSL 이 있고 그 안의 `python3` 에 CUDA PyTorch 가 있으면 WSL (`JETANK_WSL_DISTRO`, 기본 `Ubuntu-22.04` / `JETANK_WSL_USER`, 기본은 WSL 기본 사용자)
3. 둘 다 아니면 Isaac venv 의 파이썬

Windows 에서 GPU 로 학습하려면 `install_windows.ps1 -WithTorch` 로 설치한 뒤 실행 전에:

```powershell
$env:JETANK_TRAIN_PY = "$env:USERPROFILE\isaacsim_venv\Scripts\python.exe"
powershell -ExecutionPolicy Bypass -File .\run_teleop.ps1
```

처음 학습할 때 사전학습 가중치를 내려받습니다 (resnet18 45 MB, alexnet 233 MB).

### 4-3. 추론 주행

> **모델 파일 위치:** 웹 UI 의 추론 목록은 **`jetank_isaac\models\` 폴더의 `.pth` 만** 보여 줍니다.
> 다른 곳에 있는 모델은 이 폴더에 복사하거나, 웹 UI 의 업로드 버튼으로 올리세요 (업로드한 파일도 이 폴더에 저장됨, 최대 300 MB).
> - 도로 주행: ResNet18 x/y 모델 (예: `best_steering_model_xy_test.pth`, `best_steering_model_xy.pth`)
> - 충돌 회피: AlexNet blocked/free 모델 (예: 실물에서 학습한 `best_model.pth`)
>
> 스크립트 시나리오(`--scenario road --model ...`)는 경로를 직접 주므로 어느 폴더든 됩니다. `jetank_models\` 는 다운로드 보관용입니다.

`.pth` 를 올리거나 목록에서 고른 뒤 불러오기(`weights_only`) → **도로 / 충돌 / 도로+충돌** 모드 선택.
속도·조향 게인 슬라이더는 실물 LiveDemo 노트북과 같습니다. 주행 중 키를 누르면 수동 조작이 우선합니다.

### 4-4. 학습한 모델을 실물로
시뮬레이터에서 만든 `.pth` 는 실물 노트북(`real_robot/LiveDemo_*.ipynb`)과 입력 형식(224×224 BGR, 같은 정규화)이 같아서 그대로 Jetson Nano 로 옮겨 쓸 수 있습니다. 반대로 실물에서 학습한 모델도 시뮬레이터에서 돌릴 수 있습니다.

---

## 5. 스크립트 시나리오 (녹화)

```powershell
$py = "$env:USERPROFILE\isaacsim_venv\Scripts\python.exe"
$env:OMNI_KIT_ACCEPT_EULA = "YES"   # EULA 에 동의한 경우에만
mkdir videos -Force | Out-Null

# 학습 모델로 매트 위 도로 자율주행 60초 녹화 (모델이 없으면 OpenCV 선 추종으로 대체)
& $py jetank_isaac\jetank_isaac.py --scenario road --headless --duration 60 `
      --model jetank_models\best_steering_model_xy_test.pth --record videos\road.mp4

# 큐브 집어서 옮기기
& $py jetank_isaac\jetank_isaac.py --scenario pick --headless --record videos\pick.mp4
```

자주 쓰는 옵션 (`python jetank_isaac\jetank_isaac.py --help` 로 전체 확인):

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--scenario` | `road` | `teleop` / `road` / `pick` |
| `--headless` | | 창 없이 실행 |
| `--port` | 8899 | 웹 UI 포트 |
| `--main_res W H` | 1280 720 | 3인칭 카메라 해상도 |
| `--no_onboard 1` | 0 | 로봇 카메라 렌더 끄기 |
| `--model` | | 도로 주행 `.pth` |
| `--record` | | MP4 저장 경로 (H.264 yuv420p) |
| `--duration` | 0 | 시뮬레이션 초 (0 = 시나리오 기본값) |
| `--speed_gain` / `--steering_gain` | 0.2 / 0.2 | 도로 주행 게인 |
| `--camera_tilt` | 0.35 | 카메라 틸트 rad (+ 가 아래, 약 30°) |
| `--mat` | 1.4 | 매트 한 변 길이 (m) |
| `--collision` | `decomp` | 팔·그리퍼 충돌 형상 (`decomp` 볼록 분해 / `hull`) |
| `--pads` | `none` | 손가락 마찰 패드 (`none` / `urdf`) |
| `--mass_fix` | 1 | 관성 없는 더미 링크 질량을 1 g 으로 (총 약 2.1 kg) |

예전 동작이 필요하면 `--collision hull --pads urdf --mass_fix 0`.

## 6. 실물 코드를 시뮬레이터에서 돌리기

`run_teleop.ps1` 로 시뮬레이터를 켜 둔 상태에서, 실물 코드의 import 만 바꿉니다.

```python
# from SCSCtrl import TTLServo     # 실물
# from jetbot import Robot         # 실물
import sys; sys.path.insert(0, r"<레포 경로>\jetank_isaac")
from sim_shim import TTLServo, Robot

TTLServo.servoAngleCtrl(1, 30, 1, 150)   # ID1 팔 30°
robot = Robot()
robot.left_motor.value = 0.3; robot.right_motor.value = 0.3
robot.stop()
```

- 서버 주소: 환경변수 `JETANK_SIM_URL` (기본 `http://127.0.0.1:8899`)
- 비밀번호: 환경변수 `JETANK_SIM_PASSWORD`, 없으면 `jetank_isaac\teleop_password.txt` 를 읽음

## 7. 점검 스크립트

시뮬레이터(`run_teleop.ps1`)를 켠 상태에서 Isaac venv 파이썬으로 실행합니다.

| 스크립트 | 확인 내용 |
|---|---|
| `teleop_learn_test.py` | 소량 테스트 데이터로 수집 → 짧은 학습 → 추론 흐름 (끝나면 테스트 데이터 삭제) |
| `teleop_scene_test.py` | 팔 IK·시점·장면 도구 (각 시점 프레임을 타일 이미지로 저장) |
| `teleop_latency.py` | 키 입력 → 화면 반영 지연 |
| `teleop_tip_test.py` | 팔을 뻗은 채 급가속·회전·급정지할 때 넘어짐(최대 기울기) |
| `collision_dump.py` | 충돌 형상 표/이미지 저장 (`jetank_isaac.py --dump_collision <폴더>`) |

---

## 8. Gazebo 판 (ROS 2 Humble + Gazebo Fortress)

같은 로봇과 매트를 Gazebo 에서도 돌릴 수 있습니다 (Ubuntu 22.04, Windows 라면 WSL2).
설치·실행은 [jetank_gazebo/jetank_gazebo/README.md](../jetank_gazebo/jetank_gazebo/README.md) 를 보세요. 요약:

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/genius1998/jetank-IsaacSim-simulator.git
ln -s ~/ros2_ws/src/jetank-IsaacSim-simulator/jetank_gazebo/jetank_gazebo jetank_gazebo
touch jetank-IsaacSim-simulator/COLCON_IGNORE   # 레포 나머지는 빌드 대상에서 제외
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash

ros2 launch jetank_gazebo sim.launch.py              # 매트 위에 JETANK
ros2 launch jetank_gazebo road_following.launch.py \
    model_path:=$HOME/ros2_ws/src/jetank-IsaacSim-simulator/jetank_models/best_steering_model_xy_test.pth
ros2 launch jetank_gazebo pick_place.launch.py       # 집기·옮기기
```

![Gazebo 매트](media/ssafy_mat_preview.png)

## 9. 실물 JETANK 코드 (`real_robot/`)

| 파일 | 내용 |
|---|---|
| `jetank_control.py`, `jetank_control.ipynb` | 웹/키보드 조종 (시뮬레이터 웹 UI 의 원본) |
| `gamepadCtrl_en.ipynb` | 게임패드 조종 |
| `DataCollection_road_following.ipynb` | 도로 주행 데이터 수집 |
| `LiveDemo_road_following.ipynb` | 도로 주행 추론 |
| `LiveDemo_collision.ipynb` | 충돌 회피 추론 |
| `LiveDemo_road_collision.ipynb` | 도로 주행 + 충돌 회피 |

Jetson Nano 의 JetBot/JETANK 이미지(`jetbot`, `SCSCtrl` 패키지)에서 실행하는 코드입니다. 노트북의 출력 결과는 지웠습니다.

---

## 10. 도로 자율주행 개선 (시뮬레이터에서 자동 라벨링·학습)

실물에서 학습한 모델(`best_steering_model_xy_test.pth`)은 시뮬레이터에서 선을 평균 17 cm 벗어났습니다.
사람이 클릭하는 대신 **매트 도면 좌표로 정답을 자동으로 붙여** 다시 모으고 학습했습니다.

### 방법
1. **모범 주행(전문가)**: `mat_layout.json` 의 루프 선을 월드 좌표 폴리라인으로 만들고 pure pursuit 로 따라감 (평균 이탈 0.38 cm)
2. **자동 라벨**: 선 위 앞쪽 점을 로봇 카메라 위치·자세로 투영 (핀홀 800×600 → 160° 어안 224×224 역변환, KD-tree)
3. **다양성**: 선 위 임의 위치로 순간이동(옆 ±6 cm, 방향 ±30°) + 조향 잡음(OU 과정)으로 벗어났다 돌아오는 장면
4. **겨냥점 라벨**: 목표점 높이(y)는 선 위 30 cm 앞, 가로(x)는 모범 주행이 실제로 꺾는 각속도가 LiveDemo 조향식에서 나오도록 역산한 값
5. **DAgger**: 모델이 직접 운전하면서 틀리는 장면(갈림 코너)에 정답을 붙여 보강

### 결과 (같은 시작 위치, 속도 0.08 m/s, 실물 LiveDemo 와 같은 조향식)

| 모델 | 평균 이탈 | 최대 | 2 cm 이내 | 비고 |
|---|---|---|---|---|
| 모범 주행 (정답) | 0.38 cm | 1.5 cm | 100% | 상한선 |
| 기존 실물 모델 | 17.0 cm | 39.8 cm | 1% | `docs/media/videos/road_following_old_model.mp4` |
| 1차 (선 위 30 cm 앞 점 라벨) | 6.3 cm | 12.4 cm | 1% | 코너 컷팅 (라벨 정의의 한계 5.8 cm 에 근접) |
| 목표점 18 cm 앞 (정답 라벨) | 2.4 cm | 5.7 cm | 51% | 분당 21회 좌우 반전 지그재그 `road_label_18cm_zigzag.mp4` |
| 2차 (겨냥점 라벨, 4,210장) | 첫 바퀴 최대 1.7 cm | - | - | 갈림 코너에서 이탈 |
| **3차 (+ DAgger 2,808장)** | **0.72 cm** | **1.88 cm** | **100%** | 200초 4바퀴 완주, 흔들림 없음 `road_following_final.mp4` |

모델: `jetank_models/road_following/best_steering_model_xy_sim3.pth` (resnet18, 출력 x, y — 실물 노트북과 같은 형식이라 웹 UI 추론·실물 LiveDemo 에 그대로 사용 가능)

```powershell
$py = "$env:USERPROFILE\isaacsim_venv\Scripts\python.exe"; $env:OMNI_KIT_ACCEPT_EULA = "YES"
& $py jetank_isaac\jetank_isaac.py --scenario road --headless --duration 150 `
      --model jetank_models\road_following\best_steering_model_xy_sim3.pth --record videos\road_v3.mp4 --track_log videos\road_v3.csv
```

자세한 시행착오(마찰 버그, 코너 컷팅, 목표점 거리 비교, 데이터 양 실험): [docs/ROAD_FOLLOWING.md](ROAD_FOLLOWING.md)

## 11. 트래픽콘 회피 + 자율주행

매트의 갈림 3곳(빨강·파랑·초록)에서 **직진(본선) 경로에 트래픽콘이 있으면 샛길로 피하고, 없으면 직진**합니다.

![갈림 경로](media/fork_graph.png)

### 구조

```
로봇 카메라 224x224 ──┬─▶ 충돌 감지 모델 (block_near) ── 막힘 확률 > 0.5 ? ──┐
                      ├─▶ 직진 모델 (main_v2)  ─┐                         │ 예: 샛길 모델로 전환, 마지막 막힘 후 5초 유지
                      └─▶ 샛길 모델 (side_v1)  ─┴─▶ 고른 모델의 (x, y) ◀──┘ 아니오: 직진 모델
                                                     │
                                       LiveDemo 조향식 → 좌/우 모터
```

| 구성 | 파일 | 역할 |
|---|---|---|
| 직진 모델 | `jetank_models/cone_avoidance/main_v2.pth` | 본선 따라가기 (+ 샛길에서 본선으로 합류) |
| 샛길 모델 | `jetank_models/cone_avoidance/side_v1.pth` | 샛길 입구 ~ 합류까지 |
| 충돌 감지 모델 | `jetank_models/cone_avoidance/block_near.pth` | 직진 경로 앞 콘 + 갈림 입구 12 cm 이내 = 막힘 (지금 꺾어야 할 때만) |
| 트래픽콘 | `jetank_isaac/sim_cone.py` | 높이 5 cm 미니 콘, 강체 30 g |

### 성능 / 평가 (한 바퀴마다 콘 배치를 바꿔 가며 연속 주행)

| 평가 | 결과 |
|---|---|
| 어려운 배치 9가지 | 9/9 바퀴 무사고 (선에서 최대 5.2 cm) |
| 무작위 배치 | 11/11 바퀴 무사고 (최대 5.5 cm) |
| 최종 영상 4바퀴 | 4/4 무사고 |
| **합계** | **24바퀴, 콘 충돌 0, 이탈 0** |

충돌 감지 모델 검증: TP 17 / FP 2 / FN 1 / TN 386 (정확도 99.3%).

### 실행

```powershell
powershell -ExecutionPolicy Bypass -File .\run_cone_avoidance.ps1                                   # 콘 배치를 바꿔 가며 평가
powershell -ExecutionPolicy Bypass -File .\run_cone_avoidance.ps1 -Record videos\cone.mp4 -Duration 215 `
    -Cones "seq:red=L,blue=L,green=R;red=R,blue=R,green=L;red=none,blue=L,green=L;red=L,blue=none,green=R"
```
콘 배치: `red/blue/green = L | R | none` (진행 방향 기준 왼쪽/오른쪽 가지. 빨강·파랑은 L=본선, 초록은 R=본선).
녹화 영상 위에 지금 직진/샛길 모델 중 무엇으로 달리는지와 막힘 확률이 표시됩니다.

### 성공까지 핵심 3가지 (자세한 12단계 기록: [docs/CONE_AVOIDANCE.md](CONE_AVOIDANCE.md))
1. **역할별 모델 분리**: 한 모델에 "본선/샛길 조향 + 막힘 판단"을 묶었을 때는 보강할 때마다 다른 역할이 흔들렸음 (9바퀴 중 최대 2바퀴 성공). 분리 후 24/24.
2. **충돌 감지 정답 = "지금 꺾어야 할 때만"**: 처음엔 "앞 45 cm 안에 콘"을 막힘으로 가르쳐 꺾을 필요 없는 장면까지 막힘이 됐음. 학습 전에 정답 기준을 모범 주행으로 먼저 검증.
3. **차체 길이(19 cm) 고려**: 판단은 맞는데 샛길 입구에서 덜 꺾으면 앞 모서리가 옆 가지 콘을 스침 → 모범 주행에 "콘 반대쪽 1.5 cm 비켜 달리기"를 넣어 가르침. 그리고 직진 모델에 **샛길 → 본선 합류** 장면을 포함 (파랑 샛길 끝이 곧바로 초록 X자 교차점이라 필요).

### 새 옵션 (`jetank_isaac.py`, road 시나리오)

| 옵션 | 설명 |
|---|---|
| `--expert 1/2/3` | 1 = 모범 주행(pure pursuit), 2 = 정답 라벨을 조향식에 그대로(라벨 기준 검증), 3 = DAgger (모델 운전 + 모범 주행 정답) |
| `--collect DIR` | 수집 (이미지 + 라벨). `--label_mode steer` 겨냥점 라벨 |
| `--track_log CSV` | 매 프레임 위치·이탈·모델 출력 기록 |
| `--route 1 --heads ms` | 갈림 + 콘 회피 모드 (본선/샛길) |
| `--split 직진,샛길,감지` | 역할별 모델 3개 |
| `--cone_cfg` | `random`, `cycle`(27가지 순환), `seq:...`(바퀴별 지정), `red=L,blue=R,green=none` |
| `--cone_hold`, `--near_junction`, `--avoid_margin`, `--fork_bias` | 샛길 유지 시간, 막힘 기준 거리, 비켜 달리기 거리, 갈림 앞 시작 비율 |
| `--slick_body`, `--arm_pose` | 차체 마찰 0, 주행 중 팔 자세 |

## 12. 한계와 개선할 점

- **실물 검증 전**: 모든 수치는 시뮬레이터 결과입니다. 실물은 조명·카메라 노이즈·바닥 반사·모터 응답이 달라서, 시뮬 모델을 실물 데이터 소량으로 추가 학습(파인튜닝)하는 것을 권장합니다.
- **매트 크기 추정**: 매트 1.4 m 는 사진에서 추정한 값입니다. 실측해서 `--mat` 으로 맞추면 빨강 갈림의 여유(현재 콘–차체 간격 거의 0)가 정확해집니다. 실제 콘이 5 cm 보다 크면 빨강 갈림은 샛길로도 못 지나갈 수 있습니다.
- **평가 횟수**: 콘 회피 24바퀴, 도로 주행은 조건별 1회씩입니다. 조명·바닥(웹 UI 장면 도구) 변화를 넣은 평가와 반복 횟수를 늘리면 더 확실해집니다.
- **샛길 유지 시간 5초는 속도 0.08 m/s 기준**: 속도를 바꾸면 `--cone_hold` 도 샛길 길이/속도에 맞게 바꿔야 합니다. 시간 대신 "합류 감지"를 학습시키면 속도에 덜 민감해집니다.
- **모델 3개를 매 프레임 실행**: GPU 에서는 문제없지만 Jetson Nano 에서는 느릴 수 있습니다. 백본(resnet18) 하나에 출력 머리 3개를 붙이고 머리만 따로 학습하거나, TensorRT 로 변환하는 방법이 있습니다.
- **시뮬 2개 동시 시작 시 충돌**: URDF 메시 변환 폴더가 겹쳐 하나가 죽습니다. 병렬 수집은 60~80초 간격으로 띄우세요.
- **콘 외 장애물**: 지금은 트래픽콘만 학습했습니다. 웹 UI 장면 도구의 상자·사람 등으로 데이터를 늘리면 일반 장애물로 확장할 수 있습니다.

## 13. 실물 JETANK 와 비슷한 화면·물리

실물 사진 187장(`dataset_xy_test`)과 실물 주행 영상에 맞춰 시뮬레이터의 카메라 화면과 모터·제어 특성을 바꾸는 옵션입니다. 기본값은 기존과 같아서 이전 결과는 그대로 재현됩니다.

| 첫 실물 모델, 55초 | 평균 이탈 | 좌우 크게 꺾는 횟수 | 결과 |
|---|---|---|---|
| 기존 화면 + 실물 물리, 속도 0.15 | 16 cm | 20 회/분 | 선을 거의 못 읽음 |
| **실물 화면 + 실물 물리, 속도 0.15** | **4.8 cm** | 37 회/분 | **한 바퀴 완주** (실물: 46초에 3/4 바퀴) |
| 실물 화면 + 실물 물리, 속도 0.25 | 5.3 cm | 45 회/분 | 더 흔들림 |

| 옵션 | 값 | 하는 일 |
|---|---|---|
| `--look real` | | 인조잔디 바닥·벽, 노출·채도·비네팅·선명화·노이즈를 실물 사진 통계에 맞춤 (`sim_look.py`) |
| `--fish_fov` | 120 | 어안 대각 화각 (기존 160 은 실물보다 너무 휨) |
| `--camera_tilt` | 0.35 | 카메라 기울기 (0.75 이상은 차체가 화면을 가림) |
| `--real 1` | | 21 Hz 판단, 지연 0.12 s, 데드밴드 0.06, 모터 0.15 = 0.067 m/s, 응답 지연, 궤도 회전 효율 0.75, 좌우 편차 (`sim_realism.py`) |
| `--real_noise` | 0 | `--look real` 과 같이 쓸 때 노이즈 중복 방지 |
| `--view real` | | 녹화 관찰 카메라를 실물 영상(휴대폰)과 비슷한 각도로 |
| `--dump_pin` | 폴더 | 원본 핀홀 프레임 + 카메라 자세 저장 (화각 맞추기용) |

화면 맞추기 도구: `jetank_isaac/fit_camera_fish.py` (화각·기울기 후보 비교), `jetank_isaac/tools/real_vs_sim.py` (밝기·채도·대비·선명도 비교),
`jetank_isaac/tools/cte_stats.py`, `tools/smooth_stats.py` (이탈·흔들림 통계).

한계: 궤도 미끄러짐·지연·모터 응답은 추정치입니다. 실물로 "모터 0.15 로 3초 직진 거리", "왼쪽 0.3·오른쪽 0 으로 3초 회전 각도", "처음 움직이는 모터값" 을 재면
`--real_v015`, `--real_turn_eff`, `--real_deadband` 를 실측값으로 바꿀 수 있습니다. 기존 콘 회피 모델은 이 설정에서 9바퀴 중 6바퀴 무사고라서, 이 설정으로 다시 학습하는 것이 다음 단계입니다.

## 14. 조명이 바뀌어도 달리는 도로 자율주행 (선 검출 + 조향 분리)

기존 모델은 한 가지 조명에서만 학습해서 어두움·노란빛·그림자에서 이탈했습니다. 모델을 **1단계 선 검출(ResNet18 + U-Net)** 과
**2단계 조향(선 마스크만 보는 작은 CNN, 조향 각도 출력)** 으로 나눠, 조명 7종 모두 두 바퀴를 평균 0.45~0.50 cm 로 완주합니다.
자세한 과정: [docs/LIGHTING_ROBUST.md](LIGHTING_ROBUST.md)

| 조명 | 기존 sim3 | 최종 |
|---|---|---|
| 기본 / 밝음 | 0.7 cm 완주 | 0.46 / 0.45 cm 완주 |
| 어두움 / 노란빛 / 푸른빛 | 34초 / 42초 / 42초 이탈 | 0.47 / 0.46 / 0.49 cm 완주 |
| 낮은 해(그림자) / 스포트라이트 | 31초 / 20초 이탈 | 0.50 / 0.46 cm 완주 |

```powershell
powershell -ExecutionPolicy Bypass -File .\run_linemask.ps1 -Light dim -Record videos\dim.mp4
```

모델: `jetank_models/lighting/lineseg_v3.pth` (선 검출), `jetank_models/lighting/maskangle_v3.pth` (조향).

---

## 문제 해결

| 증상 | 해결 |
|---|---|
| 설치 중 경로 관련 오류 (`No such file`, `path too long`) | 2-1 의 `LongPathsEnabled` 를 켜고 PowerShell 을 새로 연 뒤 다시 설치. 레포를 짧은 경로에 두기 |
| `py -3.11` 이 없음 | python.org 에서 Python 3.11 64bit 설치 (3.12 이상은 Isaac Sim 5.1 pip 판이 지원하지 않음) |
| 실행하자마자 Isaac 이 죽음 | 드라이버 610.x + Vulkan 렌더러 문제(isaac-sim/IsaacSim#912). `jetank_isaac.py` 가 이미 `--/app/vulkan=false`(D3D12)로 실행하니 이 레포 스크립트로 실행했는지 확인 |
| 첫 실행이 아주 느림 | 셰이더 캐시를 만드는 중입니다. 두 번째부터 빨라집니다 |
| 느리거나 VRAM 부족 | `-Light`, 또는 `--main_res 480 270 --no_onboard 1` |
| 브라우저 접속 안 됨 | 콘솔에 서버 시작 로그가 나왔는지, 포트(8899)를 다른 프로그램이 쓰는지 확인. 다른 PC 에서는 접속 불가(127.0.0.1 전용) |
| 비밀번호를 모름 | `jetank_isaac\teleop_password.txt`. 지우면 다음 실행 때 새로 만들어짐 |
| Isaac 을 두 개 켰더니 죽음 | URDF 메시 변환 폴더가 겹칩니다. 한 번에 하나만 실행 |
| 학습이 CPU 로 돌아 느림 | `-WithTorch` 로 CUDA PyTorch 설치 후 `JETANK_TRAIN_PY` 지정 (4-2 참고) |
| `--scenario road` 가 모델을 안 씀 | `jetank_models\` 에 `.pth` 가 있는지, `--model` 경로 확인 (없으면 OpenCV 선 추종으로 대체) |
| 모델이 커브에서 덜 꺾고 밀려남 | (이 브랜치에서 수정) 바퀴 마찰 결합이 평균이라 회전이 1/4 만 나오던 문제. 마찰 재질 `frictionCombineMode = min` 적용 |
| 급커브에서 반대 방향으로 꺾음 | 목표점 y 가 0.5 를 넘으면 조향식 `atan2(x, (0.5-y)/2)` 분모가 음수가 됨. 라벨의 y 를 0.3 이하로 |
| 웹 UI 추론에서 새 모델이 잘 안 달림 | 학습 때 카메라 틸트는 0.35 rad(약 20° 아래). 웹 UI 의 HOME(0°)과 다르니 Y/H 로 카메라를 맞추기 |

## 모델링 메모

- 로봇 URDF·STL 메시는 [ai-practice-enterprice/jetank](https://github.com/ai-practice-enterprice/jetank) 의 `jetank_description` 을 바탕으로 질량(총 약 2.1 kg: 키트 1.73 kg + Jetson + 18650 배터리 3개), 관성, 카메라 화각, 궤도 메시 참조 등을 고쳐 만들었습니다.
- 서보 번호: 팔 회전 ID1, 어깨 ID2, 팔꿈치 ID3, 그리퍼 ID4, 카메라 틸트 ID5. 차체 앞쪽이 +X.
- 카메라: IMX219 160° 어안을 224×224 BGR 로 변환 (JetBot `Camera()` 와 같은 형식).
- 매트: SSAFY IoT Data 물류로봇 매트를 사진에서 원근 보정해 다시 그린 텍스처, 기본 1.4 m × 1.4 m (실측하면 `--mat` 으로 조정).
- Isaac 물리에서 URDF 의 서보 토크 한계(1.5 Nm)로는 팔이 처져서 `--kp_arm`, `--max_effort` 로 게인을 높여 둡니다.

## 크레딧

- 로봇 모델: [ai-practice-enterprice/jetank](https://github.com/ai-practice-enterprice/jetank) (`jetank_description`)
- 실물 노트북: Waveshare JETANK / NVIDIA JetBot 예제를 바탕으로 수정
- 시뮬레이터: NVIDIA Isaac Sim 5.1, ROS 2 Humble, Gazebo Fortress
