"""콘 비켜 가기 (numpy 만 사용, JETANK 에서 그대로 실행)
매트 지도 위에서 '선에서 옆으로 얼마나 비킬지' 후보를 여러 개 두고, 지금 위치에서 차체 크기 그대로
미리 달려 본 뒤(가상 주행) 콘에 닿지 않는 가장 작은 이동을 고른다. 없으면 뒤로 물러나 다시 고른다."""
import numpy as np, math
CAM_FWD=.085         # 실제로 도는 중심 -> 카메라 (단위: 매트 한 변 = 1, 약 1 m). 주행 기록으로 구함
HALF_W=.0925         # 차체 반폭 (사진 실측 폭 0.185)
FRONT,REAR=CAM_FWD+.08,.22-CAM_FWD   # 도는 중심에서 집게 끝 / 뒤끝
TRACK=CAM_FWD-.02    # 도는 중심에서 바퀴 앞끝 (그 앞은 집게라 폭이 좁음)
CONE_R=.018          # 콘 받침 반폭
MARGIN=.022          # 남겨 둘 간격
K_W,V_K=1.5,.15      # 회전 = K_W*조향, 전진 = V_K*속도 (주행 기록으로 구한 값)
LOOK=.12
IN_MAX,OUT_MAX=.26,.18
def body_gap(cx,cy,th,px,py):
    """차체(앞쪽 집게는 폭이 좁음)와 콘 중심 사이 거리"""
    dx,dy=px-cx,py-cy; c,s=np.cos(th),np.sin(th); x=dx*c+dy*s; y=np.abs(-dx*s+dy*c)
    a=np.hypot(np.maximum(np.maximum(-REAR-x,x-TRACK),0),np.maximum(y-HALF_W,0)); b=np.hypot(np.maximum(np.maximum(TRACK-x,x-FRONT),0),np.maximum(y-.062,0)); return np.minimum(a,b)
class Planner:
    def __init__(self,loop):
        d=np.hypot(*np.diff(np.vstack([loop,loop[:1]]),axis=0).T); keep=d>1e-6; loop=loop[keep]; d=d[keep]; c=np.r_[0,np.cumsum(d)]; self.L=c[-1]; n=int(self.L/.01); s=np.linspace(0,self.L,n,endpoint=False)
        q=np.vstack([loop,loop[:1]]); P=np.c_[np.interp(s,c,q[:,0]),np.interp(s,c,q[:,1])]
        k=np.hanning(9); k/=k.sum(); P=np.stack([np.convolve(np.r_[P[-4:,i],P[:,i],P[:4,i]],k,'valid') for i in (0,1)],1)
        T=np.roll(P,-1,0)-np.roll(P,1,0); T/=np.hypot(*T.T)[:,None]; self.P,self.n,self.ds=P,n,self.L/n
        self.N=np.c_[-T[:,1],T[:,0]]; self.TH=np.arctan2(T[:,1],T[:,0])     # N = 진행 방향의 오른쪽(코스 바깥)
        self.cur=None      # (시작 s, 시작 이동량, 이동량, 램프, 끝 s)
    def wrap(self,a): return (a+self.L/2)%self.L-self.L/2
    def near(self,x,y):
        i=((self.P[:,0]-np.asarray(x)[...,None])**2+(self.P[:,1]-np.asarray(y)[...,None])**2).argmin(-1); return i,(x-self.P[i,0])*self.N[i,0]+(y-self.P[i,1])*self.N[i,1]
    @staticmethod
    def _e(x): x=np.clip(x,0,1); return x*x*(3-2*x)
    def offset(self,i,pr):
        """pr: s0,d0,t,ramp,s1,t2,s2 (배열 가능). s0 에서 d0 -> t, s1 부터 t2, s2 부터 0(선)"""
        s0,d0,t,rp,s1,t2,s2=pr; x=self.wrap(i*self.ds-s0); f=lambda s:np.where(s-s0<0,s-s0+self.L,s-s0)
        x=np.where(x<-.3,x+self.L,x); return d0+(t-d0)*self._e(x/rp)+(t2-t)*self._e((x-f(s1))/.22)-t2*self._e((x-f(s2))/.22)
    def steer(self,x,y,th,speed,bias,pr):
        i,d=self.near(x,y); off=self.offset(i,pr) if pr is not None else 0.; j=(i+int(round(LOOK/self.ds)))%self.n; oj=self.offset(j,pr) if pr is not None else 0.
        gx=self.P[j,0]+self.N[j,0]*oj-x; gy=self.P[j,1]+self.N[j,1]*oj-y; L=np.maximum(np.hypot(gx,gy),.05); a=np.arctan2(gy,gx)-th; a=(a+np.pi)%(2*np.pi)-np.pi
        k=np.where(np.abs(a)<1.57,2*np.sin(a)/L,np.sign(a)*2/L); lim=.95*speed; return np.clip(V_K*speed*k/K_W+bias,-lim,lim),i,d-off
    def rollout(self,x,y,th,cones,pr,speed=.18,dist=None):
        """후보별 최소 간격"""
        n=len(pr[2]); X=np.full(n,x,float);Y=np.full(n,y,float);H=np.full(n,th,float); g=np.full(n,9.); st=.02; C=np.asarray(cones); far=np.zeros(n)
        for _ in range(int(dist/st)):
            s,i,d=self.steer(X,Y,H,speed,0.,pr); H=H+K_W*s*st/(V_K*speed); X=X+st*np.cos(H); Y=Y+st*np.sin(H)
            g=np.minimum(g,body_gap(X[:,None],Y[:,None],H[:,None],C[None,:,0],C[None,:,1]).min(1))
        return g
    def choose(self,x,y,th,cones):
        """반환 True(갈 수 있음)/False(뒤로 물러나야 함). 고른 경로는 self.cur"""
        i,d=self.near(x,y); s=i*self.ds
        C=[]
        for p in cones:
            k,dc=self.near(p[0],p[1]); r=self.wrap(k*self.ds-s)
            if -.25<r<.70 and abs(dc)<.5: C.append((r,p[0],p[1]))
        if not C: self.cur=None; return True
        C.sort(); last=C[0][0]
        for c in C:                      # 이어진 콘은 한 묶음으로
            if c[0]-last<.55: last=c[0]
        A=np.array([c[1:] for c in C]); g0=float(body_gap(x,y,th,A[:,0],A[:,1]).min())
        need=max(CONE_R+.004,min(CONE_R+MARGIN,g0-.004))     # 이미 콘 옆이면 지금 간격보다 가까워지지만 않게
        dist=min(max(last,0)+.45,1.2)
        if self.cur is not None:         # 지금 경로가 아직 안전하면 유지 (좌우로 흔들리지 않게)
            pr=tuple(np.array([v]) for v in self.cur)
            if self.rollout(x,y,th,A,pr,dist=dist)[0]>min(need,CONE_R+.6*MARGIN): return True
        T=[0.]+[v for z in np.arange(.02,IN_MAX+.001,.02) for v in (-z,z) if v<=OUT_MAX]; R=(.10,.18,.28); e=(s+last+REAR+.04)%self.L
        t=np.array([v for v in T for _ in R]); rp=np.array([q for _ in T for q in R]); n=len(t); d0=float(np.clip(d,-.2,.2)); e1=np.full(n,e); t2=t.copy()
        mid=[(a[0]+b[0])/2 for a,b in zip(C,C[1:]) if b[0]-a[0]>.12 and b[0]<=last+1e-6 and b[0]>.05]
        if mid:                          # 콘이 여러 개면 사이에서 이동량을 바꾸는 후보도 본다
            Z=[v for v in np.arange(-.24,.17,.04)]; A2=[(a,b,m) for m in mid[:2] for a in Z for b in Z if abs(a-b)>.05]
            t=np.r_[t,[a for a,_,_ in A2]]; t2=np.r_[t2,[b for _,b,_ in A2]]; rp=np.r_[rp,np.full(len(A2),.18)]; e1=np.r_[e1,[(s+max(m-.06,.0))%self.L for _,_,m in A2]]; n=len(t)
        g=self.rollout(x,y,th,A,(np.full(n,s),np.full(n,d0),t,rp,e1,t2,np.full(n,e)),dist=dist)
        self.gap=float(g.max()); w=lambda t:np.abs(t)*np.where(t>0,1.25,1.); cost=.5*(w(t)+w(t2))+.15*np.abs(t2-t)-.05*rp-.8*np.minimum(g-CONE_R-MARGIN,.015); cost[g<need]=9
        k=int(cost.argmin())
        if cost[k]>=9: return False
        self.cur=(s,d0,float(t[k]),float(rp[k]),float(e1[k]),float(t2[k]),e); return True
    def back(self,x,y,th):
        """물러날 때의 회전 속도: 코스 방향으로 차체를 맞춘다"""
        i=int(self.near(x,y)[0]); a=(self.TH[i]-th+math.pi)%(2*math.pi)-math.pi; return max(-.25,min(.25,a))
