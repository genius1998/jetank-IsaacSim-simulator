import sys,json,cv2,numpy as np,math,torch
sys.path.insert(0,r'..\agv'); import diag_route as D
M=r'..\jetank_upload\models'; R=json.load(open('track_drive_113645.json')); G=r'..\gui\logs\drive_113645'
for a,b in (('11:51:18','11:51:34'),('11:51:50','11:52:26')):
    d=D.DiagDriver(M+r'\diag_map.npz',M+r'\cone_real.pth',torch.device('cpu'),False)
    for r in R:
        if a<=r[7]<b:
            d.n=2 if d.pose is None else 5; q=d.step(cv2.imread(G+'\\'+r[8]),r[0],.18); print(r[7][3:],None if d.pose is None else d.pose.round(2),'%.2f'%d.err,d.mode,q and q[3],end=' | ')
            if d.mode=='look': break
    print()
