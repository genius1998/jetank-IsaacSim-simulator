"""녹화 화면(달리는 중)으로 '본 자리 기억'을 되풀이: 무엇을 어디서 처음 믿었는지, 없는 것을 기억하지 않는지"""
import sys,glob,os,time,json,types,cv2,numpy as np; sys.path.insert(0,'agv'); import drive_pick as D
from cone_avoid import Localizer; from diag_route import DiagDriver
z=np.load('jetank_upload/models/diag_map.npz'); L=Localizer(z['tex'],[float(v) for v in z['cam']],z['loop']); av=types.SimpleNamespace(np=np,loc=L,all_cand=L.cand); av._search=lambda *a:DiagDriver._search(av,*a)
T=sys.argv[1]; d='work_pick_1222/'+T; S=[json.loads(l) for l in open(d+'/state.jsonl',encoding='utf8')]; st=np.array([s['t'] for s in S])
p=D.DrivePick(lambda:None,lambda:None,lambda *a:None,types.SimpleNamespace(avoid=av),None,bus=object()); clock=[0]; D.time=types.SimpleNamespace(time=lambda:clock[0],sleep=time.sleep); tz=0; told={}; seen=[]
for g in sorted(glob.glob(d+'/*.jpg')):
    t=float(os.path.basename(g)[:-4])
    if S[abs(st-t).argmin()]['ai_state']!='주행 중' or t-tz<D.POSE_SEC: continue
    tz=clock[0]=t; im=cv2.imread(g); q=p._pose(im)
    if q is None: continue
    p._note(im,q)
    for z_ in p.fresh:
        if not any(z_[:2]==k and np.hypot(z_[2]-a,z_[3]-b)<=.12 for k,a,b in seen): seen.append((z_[:2],z_[2],z_[3])); print(T,time.strftime('%M:%S',time.localtime(t)),'멈춰 확인할 것',z_[:2],'(%.2f, %.2f)'%z_[2:])
    for k in ('cube','bin'):
        for c,X,Y in p.memo.known(k,D.ORDER):
            a=told.get((k,c))
            if a is None or np.hypot(a[0]-X,a[1]-Y)>.12: told[k,c]=(X,Y); print(T,time.strftime('%M:%S',time.localtime(t)),k,c,'(%.2f, %.2f)'%(X,Y),'차체 앞 %.0f 옆 %.0f'%tuple(100*v for v in D.to_body(q,X,Y)))
print(T,'끝:',{k:[(round(a[0],2),round(a[1],2),a[2]) for a in v] for k,v in p.memo.d.items()})
