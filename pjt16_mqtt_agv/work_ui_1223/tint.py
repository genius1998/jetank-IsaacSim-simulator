import cv2,numpy as np,glob,os,sys,time
last=''
for f in sorted(glob.glob('work_ui_1223/live2/*.jpg')):
    t=time.strftime('%H:%M',time.localtime(float(os.path.basename(f)[:-4])))
    if t==last: continue
    last=t; im=cv2.imread(f)[112:]; hs=cv2.cvtColor(im,cv2.COLOR_BGR2HSV); br=hs[...,2]>130
    if br.mean()>.1: print(t,'S %d'%np.median(hs[...,1][br]),np.median(im[br],0),end=' | ')
