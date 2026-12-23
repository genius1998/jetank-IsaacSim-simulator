import sys,cv2,os,torch,json,math,numpy as np; R=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0]=[R+'/agv']; import diag_route as D
M=R+'/jetank_upload/models/'; d=D.DiagDriver(M+'diag_map.npz',M+'cone_real.pth',torch.device('cpu'),False,log=lambda *a:None)
im=cv2.imread(sys.argv[1]); cv2.imwrite(R+'/work_ui_1223/now.png',cv2.resize(im,None,fx=3,fy=3,interpolation=cv2.INTER_CUBIC))
g=lambda p:(p[0]-D.CAM_FWD*math.cos(p[2]),p[1]-D.CAM_FWD*math.sin(p[2]))
for n,c,t in (('갈림길 후보',d.loc.cand,3),('전체',d.all_cand,8),('사선 후보',d.diag_cand,8)):
    q,e=d._search(im,c,t); d.pose=q; s=d._see(im,.18); print(n,'카메라',np.round(q,2),'err %.3f'%e,'몸 중심',np.round(g(q),2),'매트 비율 %.2f'%d.loc.on_mat(q)); print('   콘',[(round(a,2),round(b,2),round(r[2],2),'매트',tuple(np.round(m,2)),'정상 %.2f 사선 %.2f'%(d._dist(d.normal,m),d._dist(d.diag,m))) for (a,b),r,m in zip(s,d.raw[1],d._to_mat(s))])
