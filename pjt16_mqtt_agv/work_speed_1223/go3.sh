cd "$(dirname "$0")"; export PYTHONUTF8=1 PYTHONWARNINGS=ignore CAM_DT=.15
for x in a1 e4 l3 l5; do echo $x; done | xargs -P 4 -I{} sh -c 'SPEED=.18 timeout 580 ~/isaacsim_venv/Scripts/python sim3.py $(echo {} | cut -c1) $(echo {} | cut -c2) > r/c_{}.txt 2>/dev/null || echo fail > r/c_{}.fail'
