import sys,glob,os,time,json,types,cv2,numpy as np; sys.path.insert(0,'agv'); import drive_pick as D
from cone_avoid import Localizer; from diag_route import DiagDriver
z=np.load('jetank_upload/models/diag_map.npz'); L=Localizer(z['tex'],[float(v) for v in z['cam']],z['loop']); a=types.SimpleNamespace(np=np,loc=L)
f=lambda t:time.strftime('%M:%S',time.localtime(t))
T=sys.argv[1]; d='work_pick_1222/'+T; S=[json.loads(l) for l in open(d+'/state.jsonl',encoding='utf8')]; st=np.array([s['t'] for s in S])
ws={c:D.Watch('bin',c,14.6) for c in D.ORDER}; out={c:[[],[]] for c in ws}; pt=0; TR=D.Track(); tz=0
for g in sorted(glob.glob(d+'/*.jpg')):
    t=float(os.path.basename(g)[:-4])
    if S[abs(st-t).argmin()]['ai_state']!='주행 중': continue
    im=cv2.imread(g); Q=None; dn=0
    if t-tz>.8: tz=t; q,e=DiagDriver._search(a,im,L.cand,4); TR.add(tuple(float(v) for v in q) if e<=D.POSE_ERR else None,t)
    for c,w in ws.items():
        if pt: w.moved(min(t-pt,.6)*.18*.15)
        w.see(im,.03)
        if w.t and w.t[3]>=3:
            if not dn:
                dn=1; q,e=DiagDriver._search(a,im,L.cand,4); Q=TR.add(tuple(float(v) for v in q) if e<=D.POSE_ERR else None,t)
            import math
            X=None if Q is None else (round(Q[0]+(w.t[1]-.089)*math.cos(Q[2])+w.t[2]*math.sin(Q[2]),2),round(Q[1]+(w.t[1]-.089)*math.sin(Q[2])-w.t[2]*math.cos(Q[2]),2))
            b=Q is None or D.on_cell(Q,w.t[1],w.t[2],c); out[c][b].append((f(t),round(w.t[1]*100),round(w.t[2]*100),X))
            w.t=None
    pt=t
for c,(ok,no) in out.items(): print(T,c,'수거함으로 봄',len(ok),ok[:20],'| 칸이라 버림',len(no))
