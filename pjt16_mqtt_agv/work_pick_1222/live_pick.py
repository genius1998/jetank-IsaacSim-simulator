"""JETANK 카메라 화면(agv/camera)을 받아 물체를 찾고 결과를 저장. 읽기만 하고 명령은 보내지 않는다.
예: ~/isaacsim_venv/Scripts/python.exe work_pick_1222/live_pick.py --size 0.03 --n 20"""
import sys,os,time,argparse,collections
R=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0]=[R+'/agv',R+'/common']; sys.path.append(R+'/venv/Lib/site-packages')
import cv2,numpy as np,pick_vision as pv,protocol as P
a=argparse.ArgumentParser(); a.add_argument('--broker',default=P.BROKER_HOST); a.add_argument('--size',type=float,default=.03); a.add_argument('--n',type=int,default=20); a.add_argument('--sec',type=float,default=30); a=a.parse_args()
F=[]
c=P.new_client('pick-view-%d'%os.getpid()); c.on_connect=lambda c,*_: c.subscribe(P.TOPIC_CAMERA); c.on_message=lambda c,u,m: F.append(bytes(m.payload))
c.connect(a.broker,P.BROKER_PORT,10); c.loop_start(); t=time.time()
while len(F)<a.n and time.time()-t<a.sec: time.sleep(.1)
c.loop_stop(); c.disconnect(); print(len(F),'frames')
if F:
    im=[cv2.imdecode(np.frombuffer(b,np.uint8),1) for b in F]; D=collections.defaultdict(list)
    for i in im:
        for o in pv.find(i,a.size):
            if o['ok']: D[o['color']].append((o['x'],o['y'],o['width']))
    for k,v in D.items(): v=np.array(v)*100; print(k,'%d/%d'%(len(v),len(im)),'앞 %.1f 왼쪽 %.1f 폭 %.1f cm'%tuple(np.median(v,0)),'흔들림 %.2f %.2f'%tuple(v.std(0)[:2]))
    L=pv.find(im[-1],a.size); print([(o['color'],o['why'],round(o['width']*100,1),round(o['r']*100,1)) for o in L])
    d=R+'/work_pick_1222/live'; os.makedirs(d,exist_ok=True); s=time.strftime('%H%M%S'); cv2.imwrite(d+'/%s_raw.png'%s,im[-1]); cv2.imwrite(d+'/%s.jpg'%s,pv.draw(im[-1],L,3)); print(d+'/%s.jpg'%s)
