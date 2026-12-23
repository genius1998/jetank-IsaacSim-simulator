# 트래픽콘 회피 + 자율주행 (직진 모델 + 샛길 모델 + 충돌 감지 모델) 실행 / 녹화.
# 사용:
#   powershell -ExecutionPolicy Bypass -File .\run_cone_avoidance.ps1                         # 바퀴마다 콘 배치를 바꿔 가며 평가 (창 없음)
#   powershell -ExecutionPolicy Bypass -File .\run_cone_avoidance.ps1 -Record videos\cone.mp4 # 녹화 (1280x720)
#   powershell -ExecutionPolicy Bypass -File .\run_cone_avoidance.ps1 -Cones "seq:red=L,blue=L,green=R;red=R,blue=R,green=L"
# 콘 배치 형식: red/blue/green = L | R | none  (L/R = 진행 방향 기준 왼쪽/오른쪽 가지)
#   빨강·파랑은 L = 본선, R = 샛길 / 초록은 R = 본선, L = 샛길
param([string]$Cones = 'cycle', [double]$Duration = 450, [string]$Record = '')
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$py = Join-Path $env:USERPROFILE 'isaacsim_venv\Scripts\python.exe'
$m = Join-Path $here 'jetank_models\cone_avoidance'
$env:OMNI_KIT_ACCEPT_EULA = 'YES'   # NVIDIA Isaac Sim EULA 에 동의한 경우에만
$a = @("$here\jetank_isaac\jetank_isaac.py", '--scenario', 'road', '--headless', '--route', '1', '--expert', '0',
       '--heads', 'ms', '--cone_hold', '5.0',
       '--split', "$m\main_v2.pth,$m\side_v1.pth,$m\block_near.pth",
       '--cone_cfg', $Cones, '--duration', "$Duration")
if ($Record) { $a += @('--record', $Record, '--label', 'JETANK_cone_avoidance') } else { $a += @('--main_res', '320', '180') }
& $py @a
