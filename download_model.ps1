# 학습된 도로 주행 모델(.pth)을 GitHub Releases 에서 받아 jetank_models\ 에 저장하고 sha256 을 확인합니다.
# 사용: powershell -ExecutionPolicy Bypass -File .\download_model.ps1
$ErrorActionPreference = 'Stop'
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$out = Join-Path $here 'jetank_models\best_steering_model_xy_test.pth'
$url = 'https://github.com/genius1998/jetank-IsaacSim-simulator/releases/latest/download/best_steering_model_xy_test.pth'
$want = '428bccd5fc360fdcb76816c2228abaf125b59434d1e54f0472131167645a544b'
New-Item -ItemType Directory -Force -Path (Split-Path $out) | Out-Null
Write-Host "다운로드: $url"
Invoke-WebRequest -Uri $url -OutFile $out
$got = (Get-FileHash $out -Algorithm SHA256).Hash.ToLower()
if ($got -ne $want) { Write-Warning "sha256 불일치: $got"; exit 1 }
Write-Host "OK: $out"
# 웹 UI 의 추론 주행 목록은 jetank_isaac\models\ 만 보므로 거기에도 복사
$webModels = Join-Path $here 'jetank_isaac\models'
New-Item -ItemType Directory -Force -Path $webModels | Out-Null
Copy-Item $out $webModels -Force
Write-Host "웹 UI 용 복사: $webModels\best_steering_model_xy_test.pth"
