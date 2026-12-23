"""실제로 달린 자세(위치, 방향)로, 선 옆 어느 자리의 큐브/수거함이 카메라에 잘 보이는지 계산"""
import glob,os,time,sys,cv2,math,numpy as np
sys.path.insert(0,'agv'); import pick_vision as V, drive_pick as DP
from cone_avoid import Localizer
z=np.load('jetank_upload/models/diag_map.npz'); L=Localizer(z['tex'],[float(v) for v in z['cam']],z['loop']); loop=z['loop']
def loc(im):
    o=L.observe(im); sub=slice(None,None,4); e=[]
    for k in range(0,len(L.cand),400):
        _,_,ix,iy=L._px(L.cand[k:k+400],sub); e.append(np.minimum(((L.maps[0][0][iy,ix]-o[None,sub])**2).sum(2),.3).mean(1))
    return min((L.refine(L.cand[j],o,8) for j in np.argsort(np.concatenate(e))[:8]),key=lambda q:q[1])
P=[]
for f in sorted(glob.glob('work_pick_1222/tour_165040/*.jpg')):
    t=float(os.path.basename(f)[:-4])
    if time.strftime('%H:%M:%S',time.localtime(t))<'16:51:43': continue
    p,e=loc(cv2.imread(f))
    if e<.42: P.append((t,)+tuple(p))
P=np.array(P); np.save('work_pick_1222/tour_pose.npy',P); print(len(P))
T=np.roll(loop,-3,0)-np.roll(loop,3,0); T/=np.hypot(*T.T)[:,None]; N=np.c_[T[:,1],-T[:,0]]     # 진행 방향 왼쪽 (y 아래)
v,u=np.mgrid[0:224,0:224].astype(float)
def vis(q,h):
    n=0; far=0; side=[]
    for t,x,y,th in P:
        d=q-(x,y); f=d[0]*math.cos(th)+d[1]*math.sin(th); r=-d[0]*math.sin(th)+d[1]*math.cos(th)
        if not(.05<f<.40 and math.hypot(f,r)<.40): continue
        ok=all(3<U<221 and W<221 for U,W in (px(f,r+k*h) for k in (-1,1)))
        if ok: n+=1; far=max(far,f); side.append((f,r))
    return n,side
def px(f,r):
    fx,fy,cx,cy,p,ro,ch,k=V.CAM; d=ch-.015; Z,Y=f*math.cos(p)+d*math.sin(p),d*math.cos(p)-f*math.sin(p); X,Y=r*math.cos(ro)+Y*math.sin(ro),Y*math.cos(ro)-r*math.sin(ro)
    s=math.hypot(X,Y); th=math.atan2(s,Z); q=th
    for _ in range(6): q-=(q*(1+k*q*q)-th)/(1+3*k*q*q)
    return cx+fx*q*X/s,cy+fy*q*Y/s
for nm,off,h in (('큐브 왼쪽 15',.15,.02),('수거함 오른쪽 17',-.17,.05)):
    print(nm)
    for i in range(0,len(loop),20):
        q=loop[i]+N[i]*off; n,s=vis(q,h); print('  선(%.2f,%.2f) 물체(%.2f,%.2f) 보인 장수 %d'%(*loop[i],*q,n),'앞 %.2f~%.2f 옆 %.2f'%(min(a for a,_ in s),max(a for a,_ in s),-s[-1][1]) if s else '')
