import cv2,glob,os,time,sys,numpy as np
I=[]
for a,b in (('15:09:12','15:09:19'),('15:10:42','15:10:50')):
    F=[f for f in sorted(glob.glob('work_ui_1223/live4/*.jpg')) if a<=time.strftime('%H:%M:%S',time.localtime(float(os.path.basename(f)[:-4])))<=b]
    for k in np.linspace(0,len(F)-1,8).astype(int):
        m=cv2.resize(cv2.imread(F[k]),(336,336)); cv2.putText(m,time.strftime('%M:%S',time.localtime(float(os.path.basename(F[k])[:-4]))),(4,20),0,.6,(0,0,255),2); I.append(m)
cv2.imwrite('work_ui_1223/sheet.png',np.vstack([np.hstack(I[k:k+4]) for k in range(0,16,4)]))
