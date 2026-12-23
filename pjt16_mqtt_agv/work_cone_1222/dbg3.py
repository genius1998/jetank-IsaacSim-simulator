import sys,cv2,numpy as np,torch,glob,os,time
sys.path.insert(0,r'..\agv'); import diag_route as D
M=r'..\jetank_upload\models'; G=r'..\gui\logs\diag_142144'
d=D.DiagDriver(M+r'\diag_map.npz',M+r'\cone_real.pth',torch.device('cpu'),False)
for a,b in (('142440','142444'),('142645','142648'),('142926','142930'),('143107','143110'),('143244','143250')):
  for p in sorted(glob.glob(G+r'\*.jpg')):
    h=time.strftime('%H%M%S',time.localtime(float(os.path.basename(p)[:-4])))
    if a<=h<=b:
        im=cv2.imread(p); q,e=d._search(im); d.pose=q; r=[(round(u),round(v),round(c,2)) for u,v,c in d.find(im,.1)]; s=d._to_mat(d._see(im)); print(h,q.round(2),'%.2f'%e,'px',r,[(round(float(x),2),round(float(y),2),round(d._dist(d.normal,(x,y)),3)) for x,y in s])
