# JETANK 도로 주행 개선 기록 (Isaac Sim 5.1, 노트북 RTX 4050)

2026-11-28. SSAFY 물류 매트의 바깥 루프 선을 따라가는 도로 주행 모델(resnet18, 출력 = 목표점 (x, y))을
시뮬레이션에서 다시 수집·학습해 선 이탈을 17 cm → 0.7 cm 로 줄인 과정.

## 결과 요약

평가: 같은 시작 위치(매트 왼쪽 세로선, 위쪽 방향), 속도 0.08 m/s, 조향식은 실물 LiveDemo 와 동일
(`angle = atan2(x, (0.5 - y)/2)`, `steering = 0.2 * angle`). 이탈(CTE) = 로봇 중심과 도면 선 사이 최단거리.

| # | 방식 | 평균 이탈 | 최대 | 2 cm 이내 | 흔들림 (평균 회전속도) | 비고 |
|---|---|---|---|---|---|---|
| 0 | 모범 주행 (도면 좌표 pure pursuit, 정답) | 0.38 cm | 1.5 cm | 100% | 0.15 rad/s | 상한선 |
| 1 | 기존 실물 학습 모델 | 17.0 cm | 39.8 cm | 1% | 0.28 rad/s | `1_old_model.mp4` |
| 2 | 시뮬 1차: 라벨 = 선 위 30 cm 앞 점 (4,014장) | 6.3 cm | 12.4 cm | 1% | 0.17 rad/s | `2_model_point30.mp4` |
| 3 | 정답 라벨(30 cm 앞)을 조향식에 그대로 | 5.8 cm | 11.0 cm | 1% | 0.17 rad/s | `3_ideal_point30.mp4` (1차 모델은 이 한계에 근접) |
| 4 | 정답 라벨 18 cm 앞 | 2.4 cm | 5.7 cm | 51% | 2.16 rad/s, 좌우 반전 21회/분 | `4_ideal_point18.mp4` 지그재그 |
| 5 | 정답 라벨 15 cm 앞 + 조향 0.3 | 1.7 cm | 4.3 cm | 63% | 2.79 rad/s, 30회/분 | `5_ideal_point15.mp4` 심한 지그재그 |
| 6 | 시뮬 2차: 라벨 = 겨냥점 (4,210장) | 첫 바퀴 최대 1.7 cm | - | - | 0.07 rad/s | 1바퀴 끝 갈림 코너에서 매트 이탈 `6_final_model_steer.mp4` |
| 7 | **시뮬 3차: 2차 + DAgger 2,808장** | **0.72 cm** | **1.88 cm** | **100%** | 0.15 rad/s | **200초 4바퀴 완주** `7_final_model_dagger.mp4` |

## 문제와 해결

### 1. 시뮬레이터에서 조향이 1/4 만 먹음 (물리 설정 버그)
- 증상: 전문가 주행(지시 각속도 -0.95 rad/s)인데 실제 방향 변화는 약 -0.26 rad/s. 코너마다 바깥으로 20 cm 이상 밀림.
- 원인: 바퀴 재질 마찰 0 + 바닥 0.8 인데 PhysX 기본 마찰 결합이 **평균**이라 실제 마찰 0.4.
  직진은 바퀴가 굴러서 문제없지만, 제자리 회전은 바퀴가 옆으로 미끄러져야 해서 마찰이 회전을 막음.
- 해결: 마찰 재질의 `frictionCombineMode = min` → 지시 각속도 = 실제 각속도. 이후 전문가 주행 평균 이탈 0.4 cm.
- 의미: 기존 모델이 시뮬에서 못 달렸던 원인 일부는 모델이 아니라 시뮬 물리였음.

### 2. 자동 라벨링 (사람 클릭 대신)
- 매트 도면(`mat_layout.json`)의 루프 선을 월드 좌표로 바꾸고, 선 위 앞쪽 점을 로봇 카메라 위치·자세로 투영
  (핀홀 800×600 → 160° 어안 224×224 역변환). 투영 확인 이미지로 선과 정확히 겹치는 것 확인.
- 다양성: 선 위 임의 위치로 순간이동(옆 ±6 cm, 방향 ±30°) + 조향 잡음(OU 과정)으로 벗어났다 돌아오는 장면 포함.

### 3. 코너 컷팅 (30 cm 앞 점 라벨의 한계)
- 1차 모델은 시계방향 루프에서 항상 안쪽(오른쪽)으로 평균 6 cm 치우침.
- 정답 라벨을 그대로 조향식에 넣어도 5.8 cm → 모델 문제가 아니라 **라벨 정의 문제**로 확인.
  30 cm 앞을 보고 바로 꺾으면 코너에서 일찍 돌아 안쪽으로 질러감.
- 목표점을 당기면(18/15 cm) 이탈은 줄지만 심한 지그재그: 화면 아래쪽 점은 조향식 분모 `(0.5 - y)/2` 가 작아
  작은 오차에도 각도가 크게 변함.

### 4. 해결: 겨냥점 라벨 (label_mode = steer)
- 라벨 높이(y) = 선 위 30 cm 앞 점 그대로 (멀리 보는 부드러움 유지)
- 라벨 가로(x) = 모범 주행이 실제로 꺾는 각속도 w 가 나오도록 조향식을 역산한 값
  `angle = -w * 0.12 / (2 * 0.4 * gain)`, `x = (0.5 - y)/2 * tan(angle)`
- 형식은 그대로 (x, y) ∈ [-1, 1] 이라 실물 LiveDemo·웹 UI 추론 코드 변경 없음.

### 5. 갈림 코너에서 이탈 → DAgger
- 2차 모델은 첫 바퀴 최대 1.7 cm 였지만, 아래쪽 X자 갈림선이 본선과 만나는 왼쪽 아래 코너에서 직진해 매트 밖으로 나감.
- 해결: 모델이 직접 운전하게 하고 매 장면에 전문가 정답을 붙여 수집(DAgger, 2,808장), 이탈 7 cm 넘으면 다시 배치.
  2차 모델에서 이어서 8 epoch 학습 → 4바퀴 완주, 최대 1.88 cm.

### 6. 데이터 양 실험 (같은 2차 데이터에서 무작위로 뽑아 학습, 120초 주행)
| 장수 | 평균 이탈 | 결과 |
|---|---|---|
| 150 | 2.2 cm (최대 14 cm) | 2바퀴 버팀 |
| 300 | - | 갈림 코너에서 이탈 |
| 1,000 | - | 갈림 코너에서 이탈 |
| 4,210 | - | 갈림 코너에서 이탈 |
- 결론: 양을 늘린다고 그 코너가 해결되지 않았고 결과가 들쭉날쭉(한 지점에서의 운). **모델이 틀리는 장면을 모으는 것(DAgger)** 이 효과적.
  각 조건 1회씩이라 통계적으로 확정은 아님.

### 7. 기타
- 학습 속도: 노트북 RTX 4050, resnet18 224×224, batch 32 → 4,000장 1 epoch 약 75초. 검증 오차가 12 epoch 쯤 정체해 조기 종료 추가.
- 수집 속도: Isaac 시뮬 루프가 한 스레드에서 순서대로 돌아 CPU 전체 사용률은 낮지만(20 스레드 중 1개) 실시간보다 느림.
  라벨 역변환을 전수 비교 → KD-tree 로 바꿔 가속.

## 파일
- `docs/media/videos/` 대표 영상 (road_following_final.mp4, road_following_old_model.mp4, road_label_18cm_zigzag.mp4) (1280×720, 오른쪽 위 = 로봇 카메라 224×224)
- (주행 로그 CSV 는 용량 때문에 레포에 넣지 않음) 매 프레임 t, x, y, yaw, cte, 모델 출력(px, py, w), 정답 라벨(gx, gy)
- `jetank_models/road_following/best_steering_model_xy_sim3.pth` 최종 모델 (resnet18, state_dict)
- `jetank_isaac/` 수집·학습·평가 코드 (`jetank_isaac.py` 의 road 시나리오 옵션, `sim_road_tools.py`, `train_road_sim.py`)

## 재현 명령 (venv: %USERPROFILE%\isaacsim_venv)
```
# 수집 (전문가 + 잡음, 겨냥점 라벨)
python jetank_isaac.py --scenario road --headless --expert 1 --collect data2 --label_mode steer --label_ahead 0.30 --duration 450
# 학습
python train_road_sim.py --data data2 --out models/sim2.pth --epochs 20
# DAgger 수집 (모델이 운전, 전문가가 라벨)
python jetank_isaac.py --scenario road --headless --expert 3 --model models/sim2.pth --collect data3 --label_mode steer --episode 20 --perturb 0.03 15 --duration 300
python train_road_sim.py --data data2 data3 --init models/sim2.pth --epochs 8 --out models/sim3.pth
# 평가 + 영상
python jetank_isaac.py --scenario road --headless --model models/sim3.pth --duration 150 --track_log eval.csv --record final.mp4
```
