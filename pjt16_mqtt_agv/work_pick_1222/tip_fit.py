import sys,io,contextlib,math,glob,numpy as np,cv2
sys.path[:0]=['agv','work_pick_1222']
with contextlib.redirect_stdout(io.StringIO()): import two_view as T
import pick_vision as V
Q=T.Q; sh,el=Q['어깨 볼트'],Q['팔꿈치 볼트']; w=np.r_[(el-sh)[:2],0]; w/=np.linalg.norm(w)
def ray(k,p):
    K,r,t,R=T.C[k]; d=R.T@np.linalg.inv(K)@np.array([p[0],p[1],1.]); return (-R.T@t).ravel(),d
side=np.array([-w[1],w[0],0]); 
if side[0]>0: side=-side       # 파랑 칸 쪽(u 작은 쪽)
for off in (.02,.028,.035):
    P0=sh+side*off; out=[]
    for k,p in ((0,(613,853)),(0,(608,842)),(1,(585,873))):
        c,d=ray(k,p); s=((P0-c)@side)/(d@side); x=c+s*d; out.append('앞 %.1f 높이 %.1f'%((x-sh)@w*100+1.36,-x[2]*100))
    c0=T.c-sh; print('팔 중심면 %.1fcm: 집게 끝(축 기준)'%(off*100),out,'| 큐브 앞 %.1f 옆 %.1f'%(c0@w*100+1.36,(T.c-P0)@side*100))
N=(106.5507,143.298,104.0711,103.1564,.451,.012,.099,.01498)
import inspect
src=inspect.getsource(V.find)
for f in ('work_pick_1222/before.png','work_pick_1222/real_green_151832.png'):
    im=cv2.imread(f); im=im if im.shape[0]==224 else cv2.resize(im,(224,224),interpolation=cv2.INTER_AREA)
    for nm,cam,ax in (('기존',V.CAM,.061),('새값',N,.089)):
        g=V.ground.__defaults__; V.ground.__defaults__=(0.0,cam); a0=V.AXIS_TO_CAM; V.AXIS_TO_CAM=ax
        o=[x for x in V.find(im,.03,0.) if x['color']=='green']; print(f,nm,[(round(x['r']*100,1),round(x['y']*100,1),round(x['width']*100,1),x['ok']) for x in o]); V.ground.__defaults__=g; V.AXIS_TO_CAM=a0
