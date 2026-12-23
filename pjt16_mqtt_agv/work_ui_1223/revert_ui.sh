#!/bin/bash
# 2026-12-23 11:12 성공한 상태로 되돌린다 (JETANK 프로그램 + 파이 화면)
cd "$(dirname "$0")/.."; J=jetbot@172.20.10.9; P=pi@172.20.10.7; B=backup_1223/ok_1112; set -e
scp -q $B/jetank_upload/agv_client_jetank.py $B/agv/pick_arm.py $B/agv/pick_vision.py $B/agv/pick_place.py $B/agv/drive_pick.py $J:pjt16/
scp -q $B/common/protocol.py $P:pjt16/common/; scp -q $B/remote_gui.py $P:pjt16/gui/
bash work_pick_1222/start_fresh.sh
ssh -o BatchMode=yes $P 'pkill -f "[p]ython remote_gui.py --broker localhost" || true; sleep 1; cd ~/pjt16; nohup ./run_gui.sh > gui.log 2>&1 < /dev/null & sleep 5; pgrep -af [r]emote_gui.py'
