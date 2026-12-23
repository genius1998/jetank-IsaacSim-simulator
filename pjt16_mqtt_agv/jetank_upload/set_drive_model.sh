# 주행 모델 고르기: bash jetank_upload/set_drive_model.sh road_sim.pth (시뮬레이션 학습) 또는 road_real.pth (실물 사진 학습)
# 다음에 AGV 프로그램을 켤 때 적용된다 (work_pick_1222/start_fresh.sh)
case "$1" in road_sim.pth|road_real.pth) ;; *) echo "road_sim.pth 또는 road_real.pth"; exit 1;; esac
ssh -o BatchMode=yes jetbot@172.20.10.9 "ls pjt16/models/$1 && echo $1 > pjt16/drive_model.txt && cat pjt16/drive_model.txt"
