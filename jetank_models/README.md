# jetank_models

학습된 도로 주행(Road Following) 모델을 이 폴더에 둡니다. 용량(42.7 MB) 때문에 git 에는 넣지 않고 **GitHub Releases** 에 올려 두었습니다.

| 파일 | 크기 | sha256 |
|---|---|---|
| `best_steering_model_xy_test.pth` | 44,790,467 B | `428bccd5fc360fdcb76816c2228abaf125b59434d1e54f0472131167645a544b` |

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
