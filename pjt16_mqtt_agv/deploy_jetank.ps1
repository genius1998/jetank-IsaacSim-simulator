# Upload bundle + models to JETANK, then restart the AGV program
# e.g. powershell -ExecutionPolicy Bypass -File deploy_jetank.ps1 -Jetank 172.20.10.9 -Broker 172.20.10.7
param([string]$Jetank = "172.20.10.9", [string]$Broker = "172.20.10.7", [switch]$SkipModels)
$t = "jetbot@$Jetank"
$u = Join-Path $PSScriptRoot 'jetank_upload'
ssh $t "mkdir -p pjt16/models"
if ($LASTEXITCODE) { throw 'SSH failed' }
scp "$u\agv_client_jetank.py" "$PSScriptRoot\agv\pick_arm.py" "$PSScriptRoot\agv\pick_vision.py" "$PSScriptRoot\agv\pick_place.py" "$PSScriptRoot\agv\drive_pick.py" "${t}:pjt16/"
if ($LASTEXITCODE) { throw 'bundle upload failed' }
if (-not $SkipModels) {
    scp "$u\models\road_real.pth" "$u\models\road_sim.pth" "$u\models\main_v2.pth" "$u\models\side_v1.pth" "$u\models\block_near.pth" "$u\models\cone_real.pth" "$u\models\diag_map.npz" "${t}:pjt16/models/"
    if ($LASTEXITCODE) { throw 'model upload failed' }
}
ssh $t "docker exec jetbot_jupyter pkill -f agv_client_jetank.py; sleep 2; docker exec -d -w /workspace/pjt16 jetbot_jupyter sh -c 'python3 -u agv_client_jetank.py --broker $Broker > agv.log 2>&1'; sleep 5; tail -20 pjt16/agv.log"
