# 실물 JETANK 와 비슷한 화면·물리로 도로 자율주행 (실물 사진으로 학습한 첫 모델 기준으로 맞춘 설정).
# 사용:
#   powershell -ExecutionPolicy Bypass -File .\run_real_like.ps1                                   # 속도 0.15, 60초, 창 없음
#   powershell -ExecutionPolicy Bypass -File .\run_real_like.ps1 -Record videos\real_like.mp4       # 실물 영상과 비슷한 각도로 녹화
#   powershell -ExecutionPolicy Bypass -File .\run_real_like.ps1 -Speed 0.25                        # 실물에서 불안정했던 속도
#   powershell -ExecutionPolicy Bypass -File .\run_real_like.ps1 -Model jetank_models\road_following\best_steering_model_xy_sim3.pth
# 기본 모델 jetank_models\best_steering_model_xy_test.pth 는 download_model.ps1 로 받습니다.
param([string]$Model = '', [double]$Speed = 0.15, [double]$Duration = 60, [string]$Record = '', [string]$TrackLog = '')
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$py = Join-Path $env:USERPROFILE 'isaacsim_venv\Scripts\python.exe'
if (-not $Model) { $Model = Join-Path $here 'jetank_models\best_steering_model_xy_test.pth' }
$env:OMNI_KIT_ACCEPT_EULA = 'YES'   # NVIDIA Isaac Sim EULA 에 동의한 경우에만
$a = @("$here\jetank_isaac\jetank_isaac.py", '--scenario', 'road', '--headless', '--model', $Model,
       '--speed_gain', "$Speed", '--duration', "$Duration", '--arm_pose', '0,-0.9,0',
       # 화면: 실물 카메라 사진(dataset_xy_test 187장)에 맞춤
       '--look', 'real', '--fish_fov', '120', '--camera_tilt', '0.35',
       # 물리·제어: 21 Hz 판단, 지연 0.12 s, 데드밴드, 궤도 미끄러짐, 좌우 편차 (sim_realism.py)
       '--real', '1', '--real_noise', '0',
       '--view', 'real', '--seed', '3')
if ($TrackLog) { $a += @('--track_log', $TrackLog) }
if ($Record) { $a += @('--record', $Record, '--label', "JETANK_real_like_speed$Speed") } else { $a += @('--main_res', '320', '180') }
& $py @a
