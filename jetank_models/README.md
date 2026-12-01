# jetank_models

학습된 도로 주행(Road Following) 모델을 이 폴더에 둡니다. 용량(42.7 MB) 때문에 git 에는 넣지 않고 **GitHub Releases** 에 올려 두었습니다.

| 파일 | 크기 | sha256 |
|---|---|---|
| `best_steering_model_xy_test.pth` | 44,790,467 B | `428bccd5fc360fdcb76816c2228abaf125b59434d1e54f0472131167645a544b` |

## 시뮬레이터에서 학습한 모델 (`feature/cone-avoidance` 브랜치, git 에 포함)

모두 torchvision `resnet18` (state_dict), 입력 224×224 BGR 어안, 실물 노트북과 같은 정규화. 각각 50 MB 미만이라 레포에 직접 넣었습니다.

| 파일 | 출력 | 용도 | sha256 |
|---|---|---|---|
| `road_following/best_steering_model_xy_sim3.pth` | (x, y) | 도로 자율주행 (평균 이탈 0.73 cm). 웹 UI 추론·실물 LiveDemo 에 그대로 사용 가능 | `026718b88facfdf6699e432372aca7daf4ae4369317af3c9ccbc3daee41d00e4` |
| `cone_avoidance/main_v2.pth` | (x, y) | 콘 회피: 직진 모델 (샛길→본선 합류 포함) | `e493a878196f53327d5ac04320b7b4c5f08ff24ce6d590b08c55ccd63500f443` |
| `cone_avoidance/side_v1.pth` | (x, y) | 콘 회피: 샛길 모델 | `7cb497003656bd6d746e67abc4716a09e14a116f8b01b590c2a6e30ff3382bb7` |
| `cone_avoidance/block_near.pth` | 1 (logit) | 콘 회피: 충돌 감지 (직진 경로 콘 + 갈림 입구 12 cm 이내 = 막힘) | `13a844ee124d69c25b65ef6a12ca8647030b306cab0b98d79dc7eab234bc3447` |

웹 UI 추론 목록에서 쓰려면 `best_steering_model_xy_sim3.pth` 를 `jetank_isaac/models/` 에 복사하세요. 콘 회피는 `run_cone_avoidance.ps1` 로 실행합니다.

받기 (레포 루트에서):

```powershell
powershell -ExecutionPolicy Bypass -File .\download_model.ps1
```

```bash
curl -L -o jetank_models/best_steering_model_xy_test.pth \
  https://github.com/genius1998/jetank-IsaacSim-simulator/releases/latest/download/best_steering_model_xy_test.pth
```

- 구조: torchvision `resnet18`, 마지막 `fc` 를 출력 2개(x, y)로 바꾼 모델. 입력 224×224 BGR(160° 어안), JetBot/JETANK `Road_Following` 노트북과 같은 정규화.
- 웹 조종(teleop)에는 필요 없습니다. 도로 자율주행(`--scenario road`)과 웹 UI의 "추론 주행"에서만 씁니다. 없으면 `--scenario road` 는 OpenCV 검은 선 추종으로 대신 달립니다.
- **웹 UI 의 추론 목록은 `jetank_isaac/models/` 폴더만 봅니다.** `download_model.ps1` 은 그 폴더에도 복사해 줍니다. 직접 받았다면 `jetank_isaac/models/` 로 복사하거나 웹 UI 에서 업로드하세요.
- 충돌 회피 모델(`best_model.pth`, AlexNet)은 이 레포에 포함하지 않습니다. 실물에서 학습한 파일을 `jetank_isaac/models/` 에 두거나 웹 UI 에서 직접 학습하세요.
- 웹 UI 에서 직접 학습한 모델도 `jetank_isaac/models/` 에 저장됩니다.

## 조명 강건 도로 주행 (`lighting/`, feature/lighting-robust)

| 파일 | 역할 | sha256 |
|---|---|---|
| `lighting/lineseg_v3.pth` | 1단계 선 검출 (ResNet18 + U-Net, 224x224 어안 → 112x112 선 마스크) | `4d7dc02a7c75366405412c86a516b9c247a7d8ae01027598ffe193481108a18e` |
| `lighting/maskangle_v3.pth` | 2단계 조향 (선 마스크 → LiveDemo 조향 각도) | `09aba8b4d3b036be8f49e93468ddc4560f5b474f221e9e8ed900bb846d06e8da` |

사용: `--linemask jetank_models/lighting/lineseg_v3.pth,jetank_models/lighting/maskangle_v3.pth` (구조는 `jetank_isaac/sim_linemask.py`).
