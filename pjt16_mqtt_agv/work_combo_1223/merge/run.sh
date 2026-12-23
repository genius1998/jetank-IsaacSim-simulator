export PYTHONIOENCODING=utf8 PYTHONWARNINGS=ignore CAM_DT=${CAM_DT:-.15}
rm -rf agv; cp -r ../../agv agv; ~/isaacsim_venv/Scripts/python.exe apply.py agv || exit 1
sed "s#sys.path\[:0\]=\[HERE+'/agv'#sys.path[:0]=[HERE+'/merge/agv'#; s#HERE+'/out'#HERE+'/merge/out'#" ../sim.py > sim.py
for x in "$@"; do echo $x; done | xargs -P 4 -I{} sh -c 'timeout 580 ~/isaacsim_venv/Scripts/python.exe sim.py $(echo {} | cut -c1) $(echo {} | cut -c2) 2>/dev/null || echo "{} timeout/err"'
~/isaacsim_venv/Scripts/python.exe -c "
import ast,glob
for f in glob.glob('agv/*.py'): ast.parse(open(f,encoding='utf8').read(),feature_version=(3,6))
print('3.6 문법 통과')"
