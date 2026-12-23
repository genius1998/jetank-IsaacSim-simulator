# 콘 주행 녹화를 넣어 진행 기록 문장이 어떻게 나오는지
import sys,json,cv2,os,torch,time; R=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0,R+'/agv'); import diag_route as D
M=R+'/jetank_upload/models/'; T=json.load(open(R+'/work_cone_1222/track_drive_113645.json'))[:700]; d=D.DiagDriver(M+'diag_map.npz',M+'cone_real.pth',torch.device('cpu'),False,log=lambda *a:None); n=[0]
now=['']; d.tell=lambda s:print(now[0],s)
for r in T:
    im=cv2.imread(R+'/gui/logs/drive_113645/'+r[8]); d.n=3 if d.pose is None else 5; now[0]=r[7]; d.step(im,r[0],.18)
    if d.mode=='look':
        t=r[0]+.4
        for k in range(8):
            if d.mode=='look': d.step(im,t+k*.2,.18)
    if d.mode=='diag': d.mode='road'; d.pose=None; d.passed=True; d.run=0; d.t_last=r[0]
