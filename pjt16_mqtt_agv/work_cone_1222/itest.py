# 번들 파일 그대로: 가짜 카메라/모터로 AutoDriver 를 돌려 상태와 정지 명령 확인
import sys,time,json,cv2,torch; sys.path.insert(0,r'..\jetank_upload'); torch.set_num_threads(3)
import agv_client_jetank as B
from diag_sim import render; import numpy as np
rng=np.random.default_rng(0)
class Cam:
    c=[(.611,.844),(.692,.848)]
    @classmethod
    def instance(k,**a): return k()
    @property
    def value(s): return render(.37,.88,.3,s.c,rng,np.ones(3))
    def stop(s): pass
mot=[]; a=B.AutoDriver(lambda l,r:mot.append((round(l,3),round(r,3))),lambda:mot.append('STOP'),B.DEFAULT_MODELS,lambda n:Cam)
a.start()
while not a.ready: time.sleep(.2)
def show(n):
    seen=[]
    for _ in range(n):
        time.sleep(.25); s=a.status(); k=(s['ai_state'],s['ai_route'])
        if not seen or seen[-1]!=k: seen.append(k)
    print(seen,json.dumps(s,ensure_ascii=False),mot[-1])
a.enable(.18,cone=True); show(24)
a.pause('GUI',by_user=True); time.sleep(.6); print('paused',a.status()['ai_state'],mot[-1])
Cam.c=[(.691,.616)]; a.enable(.18,cone=True); show(20); a.disable(); a.enable(.18,cone=False); show(6); a.close()
