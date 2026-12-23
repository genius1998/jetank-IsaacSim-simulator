PYTHONIOENCODING=utf8 python work_pick_1222/send_cmd.py pick_place "$1" | tee /tmp/p.txt; ssh -o ConnectTimeout=8 -o BatchMode=yes jetbot@172.20.10.9 'uptime; grep -a "PICK\|수신" ~/pjt16/agv.log; docker exec jetbot_jupyter python3 /workspace/pjt16/bench/servo_read.py' 2>/dev/null
PYTHONIOENCODING=utf8 ~/isaacsim_venv/Scripts/python.exe work_pick_1222/sheet.py "$(tail -1 /tmp/p.txt)" 16
