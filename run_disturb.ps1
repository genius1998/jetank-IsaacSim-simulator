# 실제 환경 방해 요소(매트 반사·접힘·주름·먼지·얼룩, 주변 물건·케이블, 지나가는 사람 그림자) 속에서 도로 자율주행 평가.
# 사용:
#   powershell -ExecutionPolicy Bypass -File .\run_disturb.ps1                                  # 전부, 두 바퀴
#   powershell -ExecutionPolicy Bypass -File .\run_disturb.ps1 -Record videos\disturb.mp4       # 녹화 (오른쪽 패널에 카메라·선 검출)
#   powershell -ExecutionPolicy Bypass -File .\run_disturb.ps1 -Disturb glare,dirt -Light dim   # 일부만, 조명과 함께
# 방해 요소: glare, fold, wrinkle, dirt, objects, person, all
param([string]$Disturb = 'all', [string]$Light = 'normal', [double]$Duration = 95, [string]$Record = '', [string]$TrackLog = '')
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$py = Join-Path $env:USERPROFILE 'isaacsim_venv\Scripts\python.exe'
$m = Join-Path $here 'jetank_models\lighting'
$env:OMNI_KIT_ACCEPT_EULA = 'YES'   # NVIDIA Isaac Sim EULA 에 동의한 경우에만
$a = @("$here\jetank_isaac\jetank_isaac.py", '--scenario', 'road', '--headless',
       '--linemask', "$m\lineseg_v3.pth,$m\maskangle_v3.pth", '--disturb', $Disturb, '--light', $Light,
       '--duration', "$Duration", '--seed', '3')
if ($TrackLog) { $a += @('--track_log', $TrackLog) }
if ($Record) { $a += @('--record', $Record, '--label', "disturb_$Disturb", '--video_layout', 'side') } else { $a += @('--main_res', '320', '180') }
& $py @a
