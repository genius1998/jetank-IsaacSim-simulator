# 선 검출 + 조향 분리 모델로 도로 자율주행 (조명이 바뀌어도 동작).
# 사용:
#   powershell -ExecutionPolicy Bypass -File .\run_linemask.ps1                       # 기본 조명, 50초
#   powershell -ExecutionPolicy Bypass -File .\run_linemask.ps1 -Light dim -Record videos\dim.mp4
# 조명: normal | bright | dim | warm | cool | low_sun | spot | random
param([string]$Light = 'normal', [double]$Duration = 50, [string]$Record = '', [string]$TrackLog = '')
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$py = Join-Path $env:USERPROFILE 'isaacsim_venv\Scripts\python.exe'
$m = Join-Path $here 'jetank_models\lighting'
$env:OMNI_KIT_ACCEPT_EULA = 'YES'   # NVIDIA Isaac Sim EULA 에 동의한 경우에만
$a = @("$here\jetank_isaac\jetank_isaac.py", '--scenario', 'road', '--headless',
       '--linemask', "$m\lineseg_v3.pth,$m\maskangle_v3.pth", '--light', $Light, '--duration', "$Duration", '--seed', '3')
if ($TrackLog) { $a += @('--track_log', $TrackLog) }
if ($Record) { $a += @('--record', $Record, '--label', "linemask_$Light") } else { $a += @('--main_res', '320', '180') }
& $py @a
