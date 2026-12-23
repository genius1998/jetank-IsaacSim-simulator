import cv2,numpy as np,json,glob,os,math,torch,torch.nn as nn,torch.nn.functional as F,sys,time,random
C=json.load(open('cal.json'))['cam']
def project(X):          # X: N,3 (forward,right,up) ground frame -> pixel
    fx,fy,cx,cy,p,r,h,k=C; f,rt,dn=X[:,0],X[:,1],h-X[:,2]
    Z=f*math.cos(p)+dn*math.sin(p); Y=dn*math.cos(p)-f*math.sin(p); Xc=rt
    a=Xc*math.cos(r)+Y*math.sin(r); b=-Xc*math.sin(r)+Y*math.cos(r)
    q=np.hypot(a,b)+1e-9; th=np.arctan2(q,Z); t=th.copy()
    for _ in range(4): t=th/(1+k*t*t)
    return np.c_[cx+fx*t*a/q,cy+fy*t*b/q]
SS=8
def draw_cone(img,f,r,rng):
    """원뿔 콘을 실제 카메라 모델로 그려 넣는다"""
    B=rng.uniform(.0145,.0190); H=rng.uniform(.050,.076); R0=B*rng.uniform(.68,.95); R1=rng.uniform(.001,.003); yaw=rng.uniform(0,1.57); th=rng.uniform(.002,.005)
    og=np.array([rng.uniform(25,100),rng.uniform(90,160),rng.uniform(170,245)]); wh=np.array([rng.uniform(.88,1.05),1,1])*rng.uniform(155,240); bk=np.array([1,1,1.05])*rng.uniform(28,60)
    g=rng.uniform(.65,1.1); ly=rng.uniform(0,6.28); amp=rng.uniform(.05,.35)
    h,w=img.shape[:2]; c=project(np.array([[f,r,0]]))[0]; far=project(np.array([[f,r,H]]))[0]; rad=int(max(8,3.2*np.hypot(*(project(np.array([[f,r+B*1.6,0]]))[0]-c)),1.6*np.hypot(*(far-c))))
    x0,y0,x1,y1=max(0,int(c[0])-rad),max(0,int(min(c[1],far[1]))-rad),min(w,int(c[0])+rad),min(h,int(c[1])+rad)
    if x1-x0<3 or y1-y0<3: return c
    p=img[y0:y1,x0:x1].astype(np.float32); big=cv2.resize(p,None,fx=SS,fy=SS,interpolation=cv2.INTER_LINEAR); 
    def poly(X,col):
        q=(project(X)-[x0,y0]+.5)*SS; cv2.fillConvexPoly(big,cv2.convexHull((q*16).astype(np.int32)),tuple(float(v) for v in np.clip(col*g,0,255)),cv2.LINE_AA,4)
    cs=np.array([[1,1],[1,-1],[-1,-1],[-1,1]])*B; Rm=np.array([[math.cos(yaw),-math.sin(yaw)],[math.sin(yaw),math.cos(yaw)]]); sq=cs@Rm.T+[f,r]
    poly(np.r_[np.c_[sq,np.zeros(4)],np.c_[sq,np.full(4,th)]],bk); poly(np.c_[sq,np.full(4,th)],bk*1.25)
    s1=rng.uniform(.30,.42); s2=s1+rng.uniform(.12,.2); s3=rng.uniform(.62,.72); s4=s3+rng.uniform(.1,.16); a=np.linspace(0,2*np.pi,20,endpoint=False); n=26
    to=math.atan2(-r,-f)
    for i in range(n):
        z0,z1=i/n,(i+1)/n; zz=(z0+z1)/2; col=wh if s1<zz<s2 or s3<zz<s4 else og
        for lo,hi in ((-1.6,-.5),(-.5,.5),(.5,1.6)):
            aa=np.linspace(lo,hi,6)+to; mid=(lo+hi)/2+to; sh=1+amp*math.cos(mid-ly)
            P=[np.c_[f+(R0+(R1-R0)*z)*np.cos(aa),r+(R0+(R1-R0)*z)*np.sin(aa),np.full(6,th+(H-th)*z)] for z in (z0,z1)]; poly(np.vstack(P),col*sh)
    s=cv2.resize(big,(x1-x0,y1-y0),interpolation=cv2.INTER_AREA); s=cv2.GaussianBlur(s,(0,0),rng.uniform(.3,1.0)); m=(np.abs(s-p).max(2,keepdims=True)>2).astype(np.float32)
    img[y0:y1,x0:x1]=np.clip(s*m+p*(1-m)+rng.normal(0,2,s.shape)*m,0,255); return c
class Net(nn.Module):
    def __init__(s,c=16):
        super().__init__()
        def b(i,o,st=1,d=1): return nn.Sequential(nn.Conv2d(i,o,3,st,d,d,bias=False),nn.BatchNorm2d(o),nn.ReLU(True))
        s.f=nn.Sequential(b(3,16,2),b(16,c,1),b(c,c*2,2),b(c*2,c*2),b(c*2,c*2,1,2),b(c*2,c*2,1,4),b(c*2,c*2,1,8),b(c*2,c*2,1,1),nn.Conv2d(c*2,1,1))
    def forward(s,x): return s.f(x)
TOP=56
