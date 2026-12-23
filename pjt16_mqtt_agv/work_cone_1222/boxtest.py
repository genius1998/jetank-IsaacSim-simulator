# 상자 추가 전/후 주행 판단이 같은지 비교 + 실제 GUI 로 상자를 그려 저장
import sys,cv2,numpy as np,torch,glob,os,time,importlib.util,pickle
sys.path.insert(0,r'..\agv'); sys.path.insert(0,r'..\common'); import protocol as P
M=r'..\jetank_upload\models'
def load(p,n):
    s=importlib.util.spec_from_file_location(n,p); m=importlib.util.module_from_spec(s); s.loader.exec_module(m)
    return m.DiagDriver(M+r'\diag_map.npz',M+r'\cone_real.pth',torch.device('cpu'),False,log=lambda s:None)
torch.set_num_threads(3)
A,B=load(r'..\backup_1222\before_box\diag_route.py','o'),load(r'..\agv\diag_route.py','n')
hm=lambda t:time.strftime('%H%M%S',time.localtime(t)); bad=n=0; out=[]; tm=[]
for p in sorted(glob.glob(r'..\gui\logs\diag_142144\*.jpg')):
    t=float(os.path.basename(p)[:-4])
    if not any(a<=hm(t)<=b for a,b in (('143900','144300'),('145100','145500'))): continue
    im=cv2.imread(p); a=A.step(im,t,.18); b=B.step(im,t,.18); n+=1
    same=a==b and A.mode==B.mode and (A.pose is None)==(B.pose is None) and (A.pose is None or np.array_equal(A.pose,B.pose))
    bad+=not same
    if B.raw is not None:
        q=time.perf_counter(); B._make_view(t); tm.append(time.perf_counter()-q)
    if B.view and B.view[1]==t and B.view[2]:
        r=(b or ('','','본선','주행 중'))[2:]
        out.append((hm(t),open(p,'rb').read()+P.pack_boxes({'box':B.view[2],'route':r[0],'state':r[1]})))
print('frames',n,'different',bad,'with boxes',len(out),'view ms %.2f'%(1000*np.mean(tm))); pickle.dump(out,open('boxes.pkl','wb'))
