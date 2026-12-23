import sys,json,glob,os,cv2,time,torch,numpy as np; sys.path[:0]=['agv']; import pick_vision as V, diag_route as D
M='jetank_upload/models/'; d=D.DiagDriver(M+'diag_map.npz',M+'cone_real.pth',torch.device('cpu'),False,log=lambda *a:None)
fs=sorted(glob.glob('work_ui_1223/live2/*.jpg')); T=lambda f:float(os.path.basename(f)[:-4]); ims=[]
for f in fs:
    h=time.strftime('%H:%M:%S',time.localtime(T(f)))
    if not('14:14:01'<=h<='14:14:11' or '14:15:40'<=h<='14:15:44' or '14:16:02'<=h<='14:16:06' or '14:16:12'<=h<='14:16:18'): continue
    im=cv2.imread(f); q,e=d._search(im,d.all_cand,4); b=im[112:]; hs=cv2.cvtColor(b,cv2.COLOR_BGR2HSV)
    print(h,'매트 %.3f'%V.mat_share(im),'오차 %.2f 자리 %.2f %.2f'%(e,q[0],q[1]),'밝기 중앙 %d'%np.median(hs[...,2])); ims.append((h,im))
I=[ims[i][1] for i in np.linspace(0,len(ims)-1,12).astype(int)]; cv2.imwrite('work_ui_1223/offm.png',np.vstack([np.hstack(I[k:k+6]) for k in (0,6)]))
