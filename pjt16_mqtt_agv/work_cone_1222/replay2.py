# 오늘 오후 실물 주행 녹화 재생: 갈림길 판단(전체 비교 포함)과 사선에서의 위치 추적
import sys,json,cv2,numpy as np,math,torch,glob,os,time
sys.path.insert(0,r'..\agv'); import diag_route as D
M=r'..\jetank_upload\models'; G=sorted(glob.glob(r'..\gui\logs\diag_*'))[-1]; S=[]
for x in open(G+r'\log.jsonl',encoding='utf-8'):
    r=json.loads(x)
    if r['t']=='agv/sensing': q=json.loads(r['d']); S.append((r['r'],q))
st=np.array([s[0] for s in S]); F=sorted(glob.glob(G+r'\*.jpg')); hm=lambda t:time.strftime('%H:%M:%S',time.localtime(t))
d=D.DiagDriver(M+r'\diag_map.npz',M+r'\cone_real.pth',torch.device('cpu'),False,log=lambda s:print(' ',s))
run=[]; 
for p in F:
    t=float(os.path.basename(p)[:-4]); q=S[int(np.abs(st-t).argmin())][1]
    if q['manual_mode'] or q.get('ai_route')=='-': continue
    im=cv2.imread(p)
    if q['ai_route']=='사선 경로' or '사선에서' in q['ai_state']:
        if d.mode!='diag':
            a=[float(v) for v in q['ai_pose'].split(',')] if q.get('ai_pose') else None
            if a is None: continue
            d.reset(); d.mode='diag'; d.pose=np.array(a); d.t_ok=t; print(hm(t),'DIAG start',a)
        o=d.step(im,t,.18); d.cmd=(.123*.2,1.*q['ai_steer']); print('  ',hm(t)[3:],None if d.pose is None else tuple(np.round(d.pose,2)),'%.2f'%d.err,'live',q.get('ai_pose'),(o or ['','','ROAD',''])[2:]); continue
    if d.mode=='diag': d.reset()
    d.n=3 if d.pose is None else 5; d.step(im,t,.3)
    if d.mode=='look':
        x=d.pose.copy(); d.cmd=(0,0); u=t+.4; e=d.err
        for k in range(8):
            d.step(im,u+k*.2,.3)
            if d.mode!='look': break
        print(hm(t),'gate',x.round(2),'%.2f'%e,'passed',d.passed); d.mode='road'; d.pose=None; d.t_last=t
