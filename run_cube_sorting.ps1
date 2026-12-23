# 색상 큐브 분류 미션: 실물과 비슷한 화면·물리(run_real_like.ps1 과 같은 설정)에서
# 선 따라 주행 → 빨강/초록/파랑 큐브 발견 → 정지 → 팔(=카메라)을 돌려 다시 보고 → IK 로 집기 → 같은 색 수거함에 넣기.
# 사용:
#   powershell -ExecutionPolicy Bypass -File .\run_cube_sorting.ps1                                   # 창 없이, 결과만 출력
#   powershell -ExecutionPolicy Bypass -File .\run_cube_sorting.ps1 -Record videos\cube_sorting.mp4   # 따라가는 카메라로 녹화
#   powershell -ExecutionPolicy Bypass -File .\run_cube_sorting.ps1 -Seed 5                           # 다른 색 배치 + 다른 모터 편차
#   powershell -ExecutionPolicy Bypass -File .\run_cube_sorting.ps1 -Cfg "cubes=red,green,blue;bins=blue,red,green"
#   powershell -ExecutionPolicy Bypass -File .\run_cube_sorting.ps1 -Cfg test:0.26                    # 팔 동작만 시험 (주행 없음)
# 기본 모델 jetank_models\best_steering_model_xy_test.pth 는 download_model.ps1 로 받습니다.
param([string]$Model = '', [double]$Speed = 0.15, [double]$Duration = 400, [string]$Record = '', [string]$Log = '',
      [int]$Seed = 3, [string]$Cfg = 'random')
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$py = Join-Path $env:USERPROFILE 'isaacsim_venv\Scripts\python.exe'
if (-not $Model) { $Model = Join-Path $here 'jetank_models\best_steering_model_xy_test.pth' }
$env:OMNI_KIT_ACCEPT_EULA = 'YES'   # NVIDIA Isaac Sim EULA 에 동의한 경우에만
$a = @("$here\jetank_isaac\jetank_isaac.py", '--scenario', 'road', '--headless', '--model', $Model,
       '--speed_gain', "$Speed", '--duration', "$Duration", '--arm_pose', '0,0,0',   # 팔 home (실물 주행 영상과 같은 자세)
       '--look', 'real', '--fish_fov', '120', '--camera_tilt', '0.35', '--real', '1', '--real_noise', '0',
       '--sort', '1', '--sort_cfg', $Cfg, '--seed', "$Seed", '--view', 'follow')
if ($Log) { $a += @('--sort_log', $Log) }
if ($Record) { $a += @('--record', $Record, '--label', 'JETANK color cube sorting (real-like sim)') } else { $a += @('--main_res', '320', '180') }
& $py @a
