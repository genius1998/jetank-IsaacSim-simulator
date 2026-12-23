import sys,time,glob,numpy as np,cv2,torch
sys.path.insert(0,'/workspace/pjt16/bench')
import cone_avoid as A
d=A.ConeDriver('/workspace/pjt16/bench/mat_map.npz','/workspace/pjt16/bench/cone_real.pth',torch.device('cuda'),True)
I=[cv2.imread(f) for f in sorted(glob.glob('/workspace/pjt16/bench/*.jpg'))]
d.step(I[0],0,.18); T=[];t=0
for im in I[1:]:
    t+=.5; a=time.time(); r=d.step(im,t,.0); T.append(time.time()-a); print('%.0fms'%(T[-1]*1000),r[2],r[3],'err %.2f'%d.err,[tuple(round(v,2) for v in k) for k in d.cones])
a=time.time(); d.loc.search(d.loc.observe(I[0])); print('search %.2fs'%(time.time()-a))
a=time.time(); print(d.pl.choose(.70,.146,3.14,[(.5,.144)]),'choose1 %.2fs'%(time.time()-a)); d.pl.cur=None
a=time.time(); print(d.pl.choose(.85,.62,-1.57,[(.853,.45),(.70,.146)]),'choose2 %.2fs'%(time.time()-a))
a=time.time(); d.pl.choose(.85,.62,-1.57,[(.853,.45),(.70,.146)]); print('keep %.2fs'%(time.time()-a))
