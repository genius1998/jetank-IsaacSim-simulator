#!/bin/bash
# 새 화면(파이)과 새 JETANK 프로그램을 함께 올린다. 둘이 짝이라서 하나만 올리면 안 된다. JETANK 가 멈춰 있을 때만 실행
cd "$(dirname "$0")/.."; J=jetbot@172.20.10.9; P=pi@172.20.10.7; set -e
ssh -o BatchMode=yes -o ConnectTimeout=8 $J 'cd ~/pjt16; [ -d ok_1223 ] || (mkdir ok_1223; cp -p *.py ok_1223/); ls ok_1223 | wc -l'
scp -q jetank_upload/agv_client_jetank.py agv/pick_arm.py agv/pick_vision.py agv/pick_place.py agv/drive_pick.py $J:pjt16/
scp -q common/protocol.py $P:pjt16/common/; scp -q gui/remote_gui.py $P:pjt16/gui/
bash work_pick_1222/start_fresh.sh
ssh -o BatchMode=yes $P 'pkill -INT -f "[p]ython remote_gui.py --broker localhost" || true; sleep 2; pkill -f "[p]ython remote_gui.py --broker localhost" || true; sleep 1; cd ~/pjt16; nohup ./run_gui.sh > gui.log 2>&1 < /dev/null & sleep 5; pgrep -af [r]emote_gui.py; cat ~/pjt16/gui.log'
