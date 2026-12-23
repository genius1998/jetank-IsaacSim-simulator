import sys,glob,os,cv2,torch,collections,time; sys.path[:0]=['agv']; import diag_route as D
M='jetank_upload/models/'; dev=torch.device('cuda' if torch.cuda.is_available() else 'cpu'); d=D.DiagDriver(M+'diag_map.npz',M+'cone_real.pth',dev,False,log=lambda *a:None); L=D.looks_cone
for n,g in (('오늘 성공 13:46~49','work_ui_1223/live2/*.jpg'),('오늘 멈춤','work_ui_1223/now/*.jpg'),('어제','gui/logs/diag_142144/*.jpg'),('집기만','work_ui_1223/live3/*.jpg')):
    c=collections.Counter(); ex=[]
    for f in sorted(glob.glob(g))[::4]:
        h=time.strftime('%H:%M:%S',time.localtime(float(os.path.basename(f)[:-4])))
        if 'live2' in g and not '13:46:30'<h<'13:49:30': continue
        im=cv2.imread(f)
        if im is None or im.shape[0]!=224: continue
        D.looks_cone=lambda *a:True; a=d._see(im); D.looks_cone=L; b=d._see(im); c['장']+=1; c['전']+=len(a); c['후']+=len(b)
        if len(a)!=len(b): ex.append(f); 
    print(n,dict(c),[e[-14:] for e in ex[:6]],flush=True)
    if ex: I=[cv2.imread(e) for e in ex[::max(1,len(ex)//6)]][:6]; cv2.imwrite('work_ui_1223/lc_%d.png'%len(g),cv2.hconcat(I))
