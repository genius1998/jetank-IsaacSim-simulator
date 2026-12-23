import sys,json,cv2,numpy as np,math,torch
sys.path.insert(0,r'..\agv'); import diag_route as D
M=r'..\jetank_upload\models'; R=json.load(open('track_drive_113645.json')); G=r'..\gui\logs\drive_113645'
d=D.DiagDriver(M+r'\diag_map.npz',M+r'\cone_real.pth',torch.device('cpu'),False)
t=cv2.resize(cv2.imread('tex_nodiag.png'),(250,250),interpolation=cv2.INTER_AREA); c=d.loc.cand; d.loc=D.Localizer(t,d.cam,np.load('loop_new.npy')); d.loc.cand=c; print('cand',len(c))
for a,b in (('11:45:03','11:45:13'),('11:51:20','11:51:36'),('11:52:14','11:52:26'),('11:53:05','11:53:16'),('11:54:22','11:54:29')):
    print(a)
    for r in R:
        if a<=r[7]<b:
            q,e=d.loc.search(d.loc.observe(cv2.imread(G+'\\'+r[8]))); print('  ',r[7][3:],q.round(2),'%.2f'%e,'mat %.2f'%d.loc.on_mat(q),end='|')
    print()
