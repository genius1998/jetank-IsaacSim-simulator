# 방금 실물 녹화를 옛 코드와 새 코드에 넣어 본다 (0.25초 간격 화면)
import sys,cv2,os,torch,glob,importlib.util; R=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0]=[R+'/agv']
def mod(p): s=importlib.util.spec_from_file_location('dd%d'%hash(p),p); m=importlib.util.module_from_spec(s); s.loader.exec_module(m); return m
M=R+'/jetank_upload/models/'; F=sorted(glob.glob(R+'/work_ui_1223/%s/*.jpg'%sys.argv[1]))
for n,p in (('이전',R+'/work_ui_1223/diag_route.before_gate.py'),('새',R+'/agv/diag_route.py')):
    D=mod(p); d=D.DiagDriver(M+'diag_map.npz',M+'cone_real.pth',torch.device('cpu'),False,log=lambda s:print('   ',f[-8:-4],s)); print('==',n,len(F)); last=None
    for f in F:
        t=float(os.path.basename(f)[:-4]); im=cv2.imread(f)
        if last is not None and t-last>5: d.reset()
        last=t; r=d.step(im,t,.18); k=d.mode
        if k=='look':
            for i in range(9):
                r=d.step(im,t+.35+i*.15,.18)
                if d.mode!='look': break
            d.t_last=t
        if d.mode=='diag': print('   ',f[-8:-4],'-> 사선 (자리 %.2f %.2f %.2f, 물러남 %s, 명령 %s)'%(tuple(d.pose)+(d.back_until>0,d.step(im,t+2,.3)[:2]))); d.reset(); break
        if r and r[3]!=getattr(d,'_p',''): print('   ',f[-8:-4],r[3]); d._p=r[3]
