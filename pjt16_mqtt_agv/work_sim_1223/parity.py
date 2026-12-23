from common import *
import sys,base64,time; sys.path.insert(0,r'..\agv'); import auto_drive as D,torchvision
n=D.sim_line_net(torch,torchvision,torch.load(r'..\jetank_upload\models\road_sim.pth',map_location='cpu'),torch.device('cuda'),True)
f=lambda im: float(n(L.to_input(im[None],dev).half())[0,0])
i=np.full((224,224,3),235,np.uint8); i[:,100:125]=30
with torch.no_grad():
    print('세로 줄 시험 화면 (JETANK -1.36): %.2f'%f(i))
    # 도면으로 그린 곧은 선 위 정면/좌우 치우침
    for nm,(o,h) in {'가운데':(0,0),'오른쪽 5cm':(.05,0),'왼쪽 5cm':(-.05,0),'오른쪽으로 틀어짐':(0,.3)}.items():
        k=int(np.argmin(np.hypot(loop[:,0]-.5,loop[:,1]-.85))); b=torch.stack([LP[k,0]-o*torch.sin(TH[k]),LP[k,1]+o*torch.cos(TH[k]),TH[k]+h])[None]
        F_,R_,ok=rays(224,C0[None]); m=view(LT[0][None],cam_of(b),F_,R_,ok&(F_<1.6))[0][0,0].cpu().numpy(); im=np.repeat((235-205*m)[:,:,None],3,2).astype(np.uint8); print(nm,'%.2f'%f(im),'정답 %.2f'%float(label(b)[0]))
    import paho.mqtt.client as M; got=[]; c=M.Client(M.CallbackAPIVersion.VERSION2) if hasattr(M,'CallbackAPIVersion') else M.Client(); c.on_message=lambda a,b,g:got.append(g.payload); c.connect('172.20.10.7'); c.subscribe('agv/camera'); c.loop_start(); time.sleep(2); c.loop_stop()
    p=got[-1]; j=p.find(b'\xff\xd8'); 
    if j<0:
        q=json.loads(p); print({k:(v if len(str(v))<60 else len(v)) for k,v in q.items()}); v=max((v for v in q.values() if isinstance(v,str)),key=len); p=base64.b64decode(v.split(',')[-1]); j=0
    im=cv2.imdecode(np.frombuffer(p[j:],np.uint8),1); print(im.shape); im2=cv2.resize(im,(224,224)); print('지금 카메라 화면 각도 %.2f'%f(im2)); cv2.imwrite('now.jpg',im)
