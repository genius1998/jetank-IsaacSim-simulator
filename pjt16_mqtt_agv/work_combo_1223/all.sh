export PYTHONIOENCODING=utf8 PYTHONWARNINGS=ignore
rm -rf agv; cp -r ../backup_1223/good_1100 agv; ~/isaacsim_venv/Scripts/python.exe patch.py && true && ~/isaacsim_venv/Scripts/python.exe patch2.py || exit 1
for x in "$@"; do echo $x; done | xargs -P 4 -I{} sh -c 'timeout 580 ~/isaacsim_venv/Scripts/python.exe sim.py $(echo {} | cut -c1) $(echo {} | cut -c2) 2>/dev/null || echo "{} timeout/err"'
