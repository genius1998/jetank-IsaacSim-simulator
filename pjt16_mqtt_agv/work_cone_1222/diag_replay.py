# 녹화된 실제 화면(사선 테이프 붙이기 전)을 DiagDriver 에 넣어 갈림길 알아보기 / 콘 판단 / 오정지 확인
import sys,json,cv2,numpy as np,math,torch
sys.path.insert(0,r'..\agv'); import diag_route as D
M=r'..\jetank_upload\models'; R=json.load(open('track_drive_113645.json')); G=r'..\gui\logs\drive_113645'
for tag in ('tape map',):
    logs=[]; d=D.DiagDriver(M+r'\diag_map.npz',M+r'\cone_real.pth',torch.device('cpu'),False,log=logs.append)
    if tag=='no-tape map':
        t=cv2.resize(cv2.imread('tex_nodiag.png'),(250,250),interpolation=cv2.INTER_AREA); c=d.loc.cand; d.loc=D.Localizer(t,d.cam,np.load('loop_new.npy')); d.loc.cand=c
    print('==',tag); near=[]
    for r in R:
        im=cv2.imread(G+'\\'+r[8]); d.n=3 if d.pose is None else 5      # 0.5초 간격 녹화라 매번 찾기
        q=d.step(im,r[0],.18)
        if d.mode=='look':
            p=d.pose.copy(); t=r[0]+.4
            for k in range(8): q=d.step(im,t+k*.2,.18)
            print(r[7],'pose',p.round(2),'err %.2f'%d.err,'->',logs[-1],q and q[3],[tuple(np.round(c,2)) for c in d.cones]); d.mode='road'; d.pose=None; d.passed=True; d.run=0; d.t_last=r[0]
        elif q is not None: near.append(r[7][3:])
    print('near stops',near)
