"""가상 서보 + 가상 카메라로 집기 임무 전체를 돌려 본다 (팔 길이와 카메라는 계산에 쓴 값과 같다고 가정)"""
import sys,os,math,threading,time,numpy as np,cv2,glob
R=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0]=[R+'/agv',R+'/work_pick_1222']
import pick_place as PP,pick_vision as V,pick_arm as A
N=224; SS=2; v,u=np.mgrid[0:N*SS,0:N*SS]; u=(u+.5)/SS-.5; v=(v+.5)/SS-.5
f,r=V.ground(u,v); H=V.CAM[6]; D=np.stack([f,-r,np.full_like(f,-H)],-1)     # 앞, 왼쪽, 위
COL={'red':(60,60,200),'green':(95,150,60),'blue':(170,95,40)}
class W:
    def __init__(s,cube,col,binp,slip=0,miss=0,stuck=None,bw=.044):
        s.bw=bw
        s.q={1:14.6,2:76.,3:-69.9,4:-26.3,5:-29.6}; s.goal=dict(s.q); s.sp={i:100. for i in s.q}; s.k=4.722; s.t=time.time()
        s.cube=list(cube)+[.015]; s.col=col; s.bin=binp; s.held=False; s.lk=threading.Lock(); s.log=[]; s.miss=miss; s.stuck=stuck; s.low=[]
    def tick(s):
        with s.lk:
            n=time.time(); dt=(n-s.t)*FAST; s.t=n
            for i in s.q:
                if i==s.stuck: continue
                g=s.goal[i]
                if i==4 and s.near() : g=max(g,-40.5) if not s.miss else g
                m=s.sp[i]/s.k*dt; s.q[i]+=max(-m,min(m,g-s.q[i]))
            p=list(A.fk(s.q[1],s.q[2],s.q[3])); p[2]-=.018      # 실물처럼 끝이 계산보다 낮음
            if s.held:
                e=1-.023/math.hypot(p[0],p[1]); s.cube=[p[0]*e,p[1]*e,p[2]]
                if s.q[4]>-35: s.held=False; s.cube[2]=.015; s.rel=p
            elif s.near() and s.q[4]<-40 and s.goal[4]<-44 and not s.miss: s.held=True
            if p[2]<.09 and s.q[5]<-5: s.low.append('camera down while arm low')
            if p[2]<.005: s.low.append('tip under floor')
            if p[2]<.082 and math.hypot(p[0],p[1])<.14: s.low.append('tip near body')
    def near(s): p=np.array(A.fk(s.q[1],s.q[2],s.q[3])); p[2]-=.018; p[:2]*=1-.023/np.hypot(*p[:2]); return s.held or np.linalg.norm(p-s.cube)<.012
    def info(s,i): return ""
    def read(s,i): s.tick(); return s.q[i]
    def move(s,g,sp): s.tick(); s.goal.update(g); s.sp.update(sp)
    def image(s):
        s.tick(); im=np.full((N*SS,N*SS,3),(205,200,205),float); w=math.radians(s.q[1]); 
        if s.q[5]>-28:
            im=im[::SS,::SS].astype(np.uint8).copy()
            if s.held: im[56:112,88:133]=COL[s.col]
            return im
        def box(cx,cy,lo,hi,bgr,ang=0.):
            c,n=math.cos(w),math.sin(w); x=c*cx+n*cy-V.AXIS_TO_CAM; y=-n*cx+c*cy     # 카메라 좌표
            o=np.array([-x,-y,H]); a=np.array(lo); b=np.array(hi)
            # 물체는 바닥 축(yaw)에 맞춰 놓임
            c,n=math.cos(w-ang),math.sin(w-ang); RR=np.array([[c,-n,0],[n,c,0],[0,0,1.]]); oo=RR@o; dd=D@RR.T
            with np.errstate(all='ignore'): p=(a-oo)/dd; q=(b-oo)/dd
            t0=np.minimum(p,q); t1=np.maximum(p,q); tn=t0.max(-1); hit=(tn<t1.min(-1))&(tn>0); im[hit]=np.array(bgr)*np.array([.75,.6,1.])[t0.argmax(-1)[hit]][:,None]
        if s.bin is not None: box(s.bin[0],s.bin[1],(-s.bw,-s.bw,0),(s.bw,s.bw,.04),COL[s.col],-getattr(s,'th',0.))
        for ex,ey,k,c in getattr(s,'extra',[]):
            h=(s.bw,.04) if k=='bin' else (.015,.03); box(ex,ey,(-h[0],-h[0],0),(h[0],h[0],h[1]),COL[c])
        z=s.cube[2]-.015; box(s.cube[0],s.cube[1],(-.015,-.015,z),(.015,.015,z+.03),COL[s.col],getattr(s,'ca',0.))
        i=cv2.resize(im,(N,N),interpolation=cv2.INTER_AREA)+np.random.normal(0,3,(N,N,3)); return np.clip(i,0,255).astype(np.uint8)
FAST=1.0
def run(name,stop_at=None,aim=False,**k):
    w=W(**k); res=[]; st=[]; p=PP.PickPlace(w.image,lambda:None,lambda ok,m:res.append((ok,m)),bus=w,log=st.append); p.start(.03,aim_only=aim); t=time.time()
    while p.busy:
        w.tick(); time.sleep(.02)
        if stop_at and time.time()-t>stop_at: p.stop()
    d='' if k['binp'] is None or aim or w.held else '수거함 중심과 %.1fcm'%(100*math.hypot(w.cube[0]-k['binp'][0],w.cube[1]-k['binp'][1]))
    print(name,'|',res,'| %.0fs'%(time.time()-t),d,'| 경고',sorted(set(w.low)),'away',p.away,'q',{a:round(b) for a,b in w.q.items()},flush=True)
    return p,w
if __name__=='__main__':
    B=(.07,-.20)
    J=[('정면 빨강, 수거함 오른쪽 앞',dict(cube=(.18,0),col='red',binp=B)),('왼쪽 파랑, 수거함 바로 오른쪽',dict(cube=(.06,.16),col='blue',binp=(.035,-.197))),
       ('초록, 65mm 수거함',dict(cube=(.172,.04),col='green',binp=B,bw=.0325)),('초록, 수거함 가까이',dict(cube=(.172,.04),col='green',binp=(.10,-.14))),
       ('초록, 수거함 없음',dict(cube=(.16,.06),col='green',binp=None)),('초록, 수거함 멂',dict(cube=(.172,.04),col='green',binp=(.022,-.25))),
       ('못 집음',dict(cube=(.17,-.03),col='red',binp=B,miss=1)),('조준만',dict(cube=(.17,.03),col='green',binp=B,aim=True))]
    T=[threading.Thread(target=run,args=(n,),kwargs=k) for n,k in J]; [x.start() for x in T]; [x.join() for x in T]
