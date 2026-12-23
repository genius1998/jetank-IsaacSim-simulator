import json,glob,math,sys; sys.path.insert(0,r'..\agv'); import cone_avoid as A
for D in sorted(glob.glob(r'..\gui\logs\diag_*')):
    m=[]
    for x in open(D+r'\log.jsonl',encoding='utf-8'):
        r=json.loads(x)
        if r['t']!='agv/sensing': continue
        d=json.loads(r['d'])
        if d.get('ai_route')=='사선 경로' and d.get('ai_pose') and d.get('ai_cones'):
            x_,y,t=map(float,d['ai_pose'].split(','))
            for c in d['ai_cones'].split(): c=tuple(map(float,c.split(','))); m.append((round((float(A.body_gap(x_-A.CAM_FWD*math.cos(t),y-A.CAM_FWD*math.sin(t),t,*c))-.016)*100,1),d['time'][11:19],c))
    print(D[-6:],sorted(m)[:4])
