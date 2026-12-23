"""실제 매트 화면에 가상 큐브를 그려 넣고 찾는지, 위치 오차가 얼마인지 확인 (카메라 보정값은 맞다고 가정)"""
import sys,glob,os,cv2,numpy as np,math
R=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0,R+'/agv'); import pick_vision as pv
rng=np.random.RandomState(0); N=224; SS=2
v,u=np.mgrid[0:N*SS,0:N*SS]; u=(u+.5)/SS-.5; v=(v+.5)/SS-.5
f,r=pv.ground(u,v); H=pv.CAM[6]     # 바닥 교점 -> 광선 방향 (앞, 오른쪽, 아래)
D=np.stack([f,r,np.full_like(f,H)],-1)
def cube(img,cx,cy,s,yaw,bgr):
    c,sn=math.cos(yaw),math.sin(yaw); o=np.array([-cx,-cy]); o=np.array([c*o[0]+sn*o[1],-sn*o[0]+c*o[1],0]); d=np.stack([c*D[...,0]+sn*D[...,1],-sn*D[...,0]+c*D[...,1],D[...,2]],-1)
    lo=np.array([-s/2,-s/2,H-s]); hi=np.array([s/2,s/2,H])
    with np.errstate(all='ignore'): a=(lo-o)/d; b=(hi-o)/d
    t0=np.minimum(a,b); t1=np.maximum(a,b); tn=t0.max(-1); hit=(tn<t1.min(-1))&(tn>0); ax=t0.argmax(-1)
    sh=np.array([.75,.6,1.0])[ax]; im=cv2.resize(img,None,fx=SS,fy=SS,interpolation=cv2.INTER_LINEAR).astype(float)
    im[hit]=(np.array(bgr)*sh[hit][:,None]); im=cv2.resize(im,(N,N),interpolation=cv2.INTER_AREA)
    im=cv2.GaussianBlur(im,(0,0),.7)+rng.normal(0,3,im.shape); return cv2.imdecode(cv2.imencode('.jpg',np.clip(im,0,255).astype(np.uint8),[1,60])[1],1)
fs=[f for f in sorted(glob.glob(R+'/gui/logs/drive_113645/*.jpg'))]
COL={'red':(60,60,200),'green':(95,150,60),'blue':(170,95,40)}
shots=[]
for s in (.02,.03,.04):
  for col,bgr in COL.items():
    n=k=0; E=[]
    while n<60:
        im=cv2.imread(fs[rng.randint(len(fs))]); x=rng.uniform(.06,.16); y=rng.uniform(-.06,.06)   # 카메라 기준 앞/오른쪽
        near=(np.hypot(f-x,r-y)<s*1.6)[::SS,::SS]; hsv=cv2.cvtColor(im,cv2.COLOR_BGR2HSV)
        if ((hsv[...,1]<60)&(hsv[...,2]>120))[near].mean()<.99: continue      # 흰 바닥 위에만 놓음
        n+=1; g=cube(im,x,y,s,rng.uniform(0,1.57),bgr); o=[q for q in pv.find(g,s) if q['ok'] and q['color']==col]
        if o: k+=1; E.append((o[0]['x']-pv.AXIS_TO_CAM-x,-o[0]['y']-y,o[0]['width']))
        if n==1: shots.append(pv.draw(g,o,2))
    E=np.array(E); print(s,col,'found %d/%d'%(k,n),'bias fwd %.1f right %.1f mm'%tuple(E[:,:2].mean(0)*1000),'max err %.1f mm'%(np.hypot(*E[:,:2].T).max()*1000),'width %.1f mm'%(E[:,2].mean()*1000)) if k else print(s,col,'0')
cv2.imwrite(R+'/work_pick_1222/synth.jpg',np.vstack([np.hstack(shots[i:i+3]) for i in (0,3,6)]))
