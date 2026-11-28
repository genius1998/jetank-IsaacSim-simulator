# JETANK Isaac Sim 5.1 설치 (Windows). 사용: powershell -ExecutionPolicy Bypass -File .\install_windows.ps1 [-WithTorch]
param([switch]$WithTorch)
$ErrorActionPreference = 'Stop'
$venv = Join-Path $env:USERPROFILE 'isaacsim_venv'
$lp = (Get-ItemProperty HKLM:\SYSTEM\CurrentControlSet\Control\FileSystem -Name LongPathsEnabled -ErrorAction SilentlyContinue).LongPathsEnabled
if ($lp -ne 1) { Write-Warning 'LongPathsEnabled 가 꺼져 있습니다. 관리자 PowerShell 에서 README 의 명령으로 켠 뒤 다시 실행하세요.'; exit 1 }
py -3.11 --version
if (-not (Test-Path "$venv\Scripts\python.exe")) { py -3.11 -m venv $venv }
$py = "$venv\Scripts\python.exe"
& $py -m pip install --upgrade pip
& $py -m pip install "isaacsim[all,extscache]==5.1.0" --extra-index-url https://pypi.nvidia.com
& $py -m pip install opencv-python-headless==4.11.0.86 scipy==1.15.3 trimesh==4.5.1 imageio-ffmpeg==0.8.2
if ($WithTorch) { & $py -m pip install torch==2.7.0 torchvision==0.22.0 --index-url https://download.pytorch.org/whl/cu128 }
& $py -c "import isaacsim, cv2, scipy, trimesh; print('설치 확인 OK')"
