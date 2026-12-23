"""집기 직전 로봇 화면에서 매트 칸과 큐브 모서리로 카메라 위치·큐브 위치를 다시 재고, 사진 2장 결과와 비교"""
import sys,io,contextlib,numpy as np
from scipy.optimize import least_squares
sys.path[:0]=['agv','work_pick_1222']
import pick_vision as V
with contextlib.redirect_stdout(io.StringIO()): import two_view as T
S=.98
def proj(F,Rg,h,c):
    fx,fy,cx,cy,p,r,ch,k=c; F,Rg,h=map(np.asarray,(F,Rg,h)); d=ch-h
    y=d*np.cos(p)-F*np.sin(p); z=d*np.sin(p)+F*np.cos(p); x=Rg
    x,y=x*np.cos(r)+y*np.sin(r),-x*np.sin(r)+y*np.cos(r)
    n=np.hypot(x,y); th=np.arctan2(n,z); q=th.copy()
    for _ in range(8): q=th/(1+k*q*q)
    return np.c_[cx+fx*q*x/n,cy+fy*q*y/n]
M=np.array([(.23,.594),(.08,.594),(.23,.745),(.08,.745),(.427,.768),(.575,.768),(.427,.922)])*S
I=np.array([(183,109.5),(214,109.5),(163,83.5),(191.5,86.5),(104.5,76.5),(68,77),(106,66)])
CI=np.array([(94.5,135),(115,136),(93.5,111.5),(115,111.5),(96,99),(115,99)])
def rel(P,q):   # 매트 (u,v) -> 카메라 앞, 오른쪽. 방향각 0 = +v, 오른쪽 = -u
    d=P-q[:2]; s,c=np.sin(q[2]),np.cos(q[2]); return d[:,0]*s+d[:,1]*c, -d[:,0]*c+d[:,1]*s
def cube(q):
    s,c=np.sin(q[5]),np.cos(q[5]); o=[]
    for f,r,h in ((-1,-1,0),(-1,1,0),(-1,-1,2),(-1,1,2),(1,-1,2),(1,1,2)): o.append((q[3]+.015*(f*c-r*s),q[4]+.015*(f*s+r*c),.015*h))
    return np.array(o).T
for name,free in (('기존 보정값',()),('숙임각만 다시',(4,)),('숙임각+높이',(4,6)),('숙임각+높이+기울기+세로초점',(4,6,5,1))):
    def res(q,full=False):
        c=list(V.CAM)
        for i,j in enumerate(free): c[j]=q[6+i]
        a=proj(*rel(M,q),0.,c)-I; b=proj(*cube(q),c)-CI
        return (a,b,c) if full else np.r_[a.ravel(),b.ravel()]
    s=least_squares(res,[.4,.38,0,.15,0,0]+[V.CAM[j] for j in free],loss='soft_l1'); q=s.x; a,b,c=res(q,True)
    si,co=np.sin(q[2]),np.cos(q[2]); cm=q[:2]+np.array([q[3]*si-q[4]*co,q[3]*co+q[4]*si])
    print('%-24s 매트오차 %.1f 큐브오차 %.1f px | 카메라 매트위치 %s 방향 %.0f도 | 카메라->큐브 앞 %.1fcm 오른쪽 %.1f | 큐브 매트위치 %s |'%(name,np.sqrt((a**2).sum(1).mean()),np.sqrt((b**2).sum(1).mean()),(q[:2]*100).round(1),np.degrees(q[2]),q[3]*100,q[4]*100,(cm*100).round(1)),np.round(q[6:],3))
