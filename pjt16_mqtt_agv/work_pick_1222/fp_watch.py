"""녹화된 실제 주행(큐브 없음)에서 Watch 가 멈추라고 하는지"""
import sys,glob,os,cv2; sys.path.insert(0,'agv'); import drive_pick as D
for d in ('gui/logs/drive_113645','gui/logs/drive_115701','gui/logs/diag_142144','work_pick_1222/tour_165040'):
    fs=sorted(glob.glob(d+'/*.jpg')); 
    for kind,col in (('cube',None),('cube','green'),('bin','green')):
        w=D.Watch(kind,col,14.6); tp=None; ev=[]; told=0
        for f in fs:
            t=float(os.path.basename(f)[:-4]); w.moved(0 if tp is None else min(t-tp,1)*.18*.15); tp=t; w.see(cv2.imread(f),.03)
            if w.t and w.t[3]>=3 and not told: told=1; ev.append((os.path.basename(f)[5:13],w.t[0],round(w.t[1],2),round(w.t[2],2)))
            if w.arrived(): w.t=None
            if not w.t: told=0
        print(d[-12:],len(fs),kind,col,len(ev),ev[:14],flush=True)
