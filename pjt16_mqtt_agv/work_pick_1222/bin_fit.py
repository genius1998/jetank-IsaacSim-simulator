"""저장된 화면에서 수거함 위치를 상자 모서리 맞추기로 재고, 간단한 계산법과 비교"""
import sys,glob,os,time,cv2,numpy as np
from scipy.optimize import least_squares
sys.path[:0]=['agv']; import pick_vision as V
def proj(F,Rg,h,c=V.CAM):
    fx,fy,cx,cy,p,r,ch,k=c; F,Rg,h=[np.asarray(t,float) for t in (F,Rg,h)]; d=ch-h
    y=d*np.cos(p)-F*np.sin(p); z=d*np.sin(p)+F*np.cos(p); x=Rg
    x,y=x*np.cos(r)+y*np.sin(r),-x*np.sin(r)+y*np.cos(r); n=np.hypot(x,y); th=np.arctan2(n,z); q=th.copy()
    for _ in range(8): q=th/(1+k*q*q)
    return np.c_[cx+fx*q*x/n,cy+fy*q*y/n]
f=[f for f in sorted(glob.glob('work_pick_1222/run_162031/*.jpg')) if time.strftime('%M:%S',time.localtime(float(os.path.basename(f)[:-4])))=='21:03'][0]
im=cv2.imread(f); k=9; c=cv2.resize(im[80:150,135:205],None,fx=k,fy=k,interpolation=cv2.INTER_CUBIC)
for x in range(140,205,10): cv2.putText(c,str(x),((x-135)*k,12),0,.45,(255,0,0),1); cv2.line(c,((x-135)*k,14),((x-135)*k,20),(255,0,0),1)
for y in range(85,150,5): cv2.putText(c,str(y),(0,(y-80)*k+4),0,.45,(255,0,0),1); cv2.line(c,(28,(y-80)*k),(34,(y-80)*k),(255,0,0),1)
cv2.imwrite('work_pick_1222/bin9.png',c)
o=[o for o in V.find(im,.03,0,kind='bin') if o['ok']][0]; print('지금 방식',{k:o[k] for k in('x','y','r','width')})
hsv=cv2.cvtColor(cv2.GaussianBlur(im,(3,3),0),cv2.COLOR_BGR2HSV); m=((hsv[...,0]>45)&(hsv[...,0]<85)&(hsv[...,1]>52)&(hsv[...,2]>50)).astype(np.uint8)
I=np.array([(151,104),(194.5,112.5),(152,85.5),(181.5,92),(147,138),(185,144)],float)
K=[(-1,-1,1),(-1,1,1),(1,-1,1),(1,1,1),(-1,-1,0),(-1,1,0)]
for nm,free in (('88x40 고정',0),('크기만 자유(비율 유지)',1),('폭,높이 자유',2)):
    def res(q):
        S=.088*(q[3] if free==1 else 1); H=.04*(q[3] if free==1 else 1)
        if free==2: S,H=q[3]*.088,q[4]*.04
        P=np.array(K,float); c,s=np.cos(q[2]),np.sin(q[2]); u=q[0]+S/2*(P[:,0]*c-P[:,1]*s); v=q[1]+S/2*(P[:,0]*s+P[:,1]*c)
        return (proj(u,v,P[:,2]*H)-I).ravel()
    B=least_squares(res,[.17,.09,.2]+[1.]*free); q=B.x
    print(nm,'카메라에서 앞 %.1f 오른쪽 %.1f 각 %.0f'%(q[0]*100,q[1]*100,np.degrees(q[2])),'비율',q[3:].round(2),'축에서 r %.1fcm'%(np.hypot(q[0]+V.AXIS_TO_CAM,q[1])*100),'카메라 기준 오른쪽 %.0f도'%np.degrees(np.arctan2(q[1],q[0]+V.AXIS_TO_CAM)),'오차 %.1fpx'%np.sqrt((res(q)**2).reshape(-1,2).sum(1).mean()))
import pick_arm as A
print([(r,[A.ik_rz(r,z) and tuple(round(t) for t in A.ik_rz(r,z)) for z in(.08,.09,.10,.13)]) for r in(.22,.23,.24,.25,.26,.265)])
