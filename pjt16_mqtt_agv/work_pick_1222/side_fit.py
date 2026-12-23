"""옆모습 사진 1장에서 실제 팔 각도 재기: 매트 색 칸으로 카메라 자세 -> 로봇 위치 -> 팔꿈치 위치"""
import numpy as np,cv2
from scipy.optimize import least_squares
P=[((.08,.745),(400,387)),((.08,.594),(646,391)),((.23,.594),(627,546)),((.23,.745),(340,542)),((.253,.072),(1560,575)),((.402,.072),(1663,775)),((.6,.22),(1497,1170)),((.6,.07),(1862,1158)),((.427,.768),(168,832))]
X=np.array([[a[0],a[1],0] for a,_ in P]); U=np.array([b for _,b in P],float)
def proj(p,rv,t,f): return cv2.projectPoints(np.asarray(p,float).reshape(-1,3),rv,t,np.array([[f,0,960],[0,f,720],[0,0,1.]]),None)[0].reshape(-1,2)
best=None
for f in range(900,2600,20):
    ok,rv,t=cv2.solvePnP(X,U,np.array([[f,0,960],[0,f,720],[0,0,1.]]),None)
    e=np.sqrt(((proj(X,rv,t,f)-U)**2).sum(1).mean())
    if best is None or e<best[0]: best=(e,f,rv,t)
e,f,rv,t=best; R=cv2.Rodrigues(rv)[0]; print('PnP rms px %.1f f %d cam pos'%(e,f),(-R.T@t).ravel().round(3))
crop=lambda x,y:(x/2.5+860,y/2.5+330)
O={'wf':crop(500,1440),'wr':crop(1195,1407),'tilt':crop(372,775),'elbow':crop(1245,412),'fin_near':crop(88,400),'fin_far':crop(72,170)}
def world(p,q):   # robot frame (x fwd, y left, z up) -> mat (forward = +y mat). q: bx,by,heading,scale
    c,s=np.cos(q[2]),np.sin(q[2]); x,y,z=p
    # heading 0: fwd=+Y mat; left (from above, y-down map) of +Y(down) = +X
    fw=np.array([s,c]); lf=np.array([c,-s]); w=np.array([q[0],q[1]])+(fw*x+lf*y)*q[3]
    return [w[0],w[1],-z*q[3]]
def arm(r,y,z,yaw):  # arm frame at axis
    c,s=np.cos(yaw),np.sin(yaw); return (.0445+c*r-s*y,s*r+c*y,z)
SC=1.0
def model(v,L1=.095,side=.026,wy=.086):
    q=[v[0],v[1],v[2],SC]; yaw=v[3]; a=v[4]
    pts=[world((.0625,wy,.0297),q),world((-.056,wy,.0297),q),world(arm(.0248,side,.1355-.0,yaw),q),world(arm(.0136+L1*np.cos(a),side,.1683+L1*np.sin(a),yaw),q)]
    return proj(pts,rv,t,f)
obs=np.array([O[k] for k in('wf','wr','tilt','elbow')])
for SC in (.8,.9,1.0,):
  for L1 in (.090,.095):
    for side in (.020,.03):
      best=min((least_squares(lambda v:np.r_[(model(v,L1,side)-obs).ravel(),v[3]*8],[.3,.35,0,0,a0]) for a0 in (.5,1.5,2.5)),key=lambda r:r.cost)
      v=best.x; print('mat scale',SC,'L1',L1,'side',side,'pose',v[:2].round(3),'heading %.0f armyaw %.0f upper arm angle %.0f deg'%tuple(np.degrees(v[2:])),'res',best.fun[:8].round(0))
print('---- scale free')
def gnd(p):  # pixel -> mat ground
    d=R.T@np.array([(p[0]-960)/f,(p[1]-720)/f,1]); c=(-R.T@t).ravel(); k=-c[2]/d[2]; return (c+k*d)[:2]
a,b,c=gnd((597,814)),gnd((665,811)),gnd((672,775))
print('cube front bottom edge in mat units %.4f -> mat side %.2f m'%(np.linalg.norm(a-b),.03/np.linalg.norm(a-b)), 'near corner',b.round(3))
for L1 in (.09,.095):
  for side in (.02,.03):
    def fun(v):
        global SC; SC=v[5]; return np.r_[(model(v,L1,side)-obs).ravel(),v[3]*3]
    best=min((least_squares(fun,[.4,.32,0,0,a0,1.1]) for a0 in (1.5,2.5,2.9)),key=lambda r:r.cost); v=best.x
    print('L1',L1,'side',side,'pose',v[:2].round(3),'heading %.0f armyaw %.0f upper %.0f deg'%tuple(np.degrees(v[2:5])),'scale %.2f'%v[5],'res',best.fun[:8].round(0))
    SC=v[5]
    q=[v[0],v[1],v[2],SC]; E=np.array([.0136+L1*np.cos(v[4]),.1683+L1*np.sin(v[4])])
    for b in (-20,-10,0,6,10,20):
        g=[proj([world(arm(E[0]+.16*np.cos(np.radians(b)),y,E[1]+.16*np.sin(np.radians(b)),v[3]),q)],rv,t,f)[0].round(0) for y in (.03,-.03)]; print('  forearm',b,'tips px',g,'photo',np.round(O['fin_near']),np.round(O['fin_far']))
