import sys,glob,os,time,json,types,cv2,numpy as np; sys.path.insert(0,'agv'); import drive_pick as D,pick_vision as V
from cone_avoid import Localizer; from diag_route import DiagDriver
z=np.load('jetank_upload/models/diag_map.npz'); L=Localizer(z['tex'],[float(v) for v in z['cam']],z['loop']); av=types.SimpleNamespace(np=np,loc=L,all_cand=L.cand); av._search=lambda *a:DiagDriver._search(av,*a)
d='work_pick_1222/'+sys.argv[1]; a,b=sys.argv[2:4]; S=[json.loads(l) for l in open(d+'/state.jsonl',encoding='utf8')]; st=np.array([s['t'] for s in S]); last=0; tr=D.Track()
for g in sorted(glob.glob(d+'/*.jpg')):
    t=float(os.path.basename(g)[:-4]); tt=time.strftime('%M:%S',time.localtime(t))
    if not a<=tt<=b or t-last<.7 or S[abs(st-t).argmin()]['ai_state']!='주행 중': continue
    last=t; im=cv2.imread(g); q,e=av._search(im,L.cand,4); q=tr.add(tuple(q) if e<.47 else None,t)
    if q is None: continue
    for k in ('cube','bin'):
        for o in V.find(im,.03,0,V.COLORS,k,near=0.,far=.55):
            if o['why'] in ('','너무 멂','둘레가 흰 바닥이 아님') and o['area']>40:
                X,Y=D.to_mat(q,o['x'],o['y'])
                if not(0<X<1 and 0<Y<1): print(tt,k,o['color'],'매트 (%.2f,%.2f)'%(X,Y),'앞%.0f 옆%.0f 폭%.1f'%(o['x']*100,o['y']*100,o['width']*100),o['why'])
