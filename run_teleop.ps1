# JETANK 웹 조종 실행 (headless). 사용: powershell -ExecutionPolicy Bypass -File .\run_teleop.ps1 [-Light] [-Port 8899]
param([switch]$Light, [int]$Port = 8899)
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$py = Join-Path $env:USERPROFILE 'isaacsim_venv\Scripts\python.exe'
$env:OMNI_KIT_ACCEPT_EULA = 'YES'   # NVIDIA Isaac Sim EULA 에 동의한 경우에만
$a = @("$here\jetank_isaac\jetank_isaac.py", '--scenario', 'teleop', '--headless', '--port', "$Port")
if ($Light) { $a += @('--main_res', '640', '360', '--no_onboard', '1') }
Write-Host "브라우저: http://127.0.0.1:$Port  (비밀번호: $here\jetank_isaac\teleop_password.txt, 첫 실행 후 생성)"
& $py @a
