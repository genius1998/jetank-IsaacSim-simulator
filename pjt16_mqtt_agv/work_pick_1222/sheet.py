import sys,glob,cv2,numpy as np,os,time
fs=sorted(glob.glob(sys.argv[1]+'/*.jpg')); print(len(fs)); ims=[]
a=int(sys.argv[2]) if len(sys.argv)>2 else 4
for i in np.linspace(a,len(fs)-1,20):
    f=fs[int(i)]; m=cv2.resize(cv2.imread(f),(380,380)); cv2.putText(m,time.strftime('%M:%S',time.localtime(float(os.path.basename(f)[:-4]))),(5,22),0,.7,(0,0,255),2); ims.append(m)
cv2.imwrite('work_pick_1222/pick_sheet.jpg',np.vstack([np.hstack(ims[k:k+5]) for k in range(0,20,5)]))
