"""녹화된 실제 주행 화면에서, 달리며 큐브(왼쪽)/수거함(오른쪽)으로 잘못 볼 것이 있는지"""
import sys,glob,os,collections,cv2,numpy as np
R=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0,R+'/agv'); import pick_vision as V
V.NEAR=0
S=[]
for d in ('drive_113645','drive_115701','diag_142144'):
    C=collections.Counter(); W={}
    fs=sorted(glob.glob(R+'/gui/logs/%s/*.jpg'%d))
    for f in fs:
        im=cv2.imread(f)
        if im is None: continue
        for kind in ('cube','bin'):
            for o in V.find(im,.03,0,kind=kind):
                if not o['ok']: continue
                s=o['y'] if kind=='cube' else -o['y']
                if .08<s<.26 and .10<o['x']<.42:
                    C[kind,o['color']]+=1; W.setdefault((kind,o['color']),[]).append((f,round(o['x'],2),round(s,2),round(o['width'],3)))
    print(d,len(fs),dict(C))
    for k,v in W.items(): print(' ',k,[(os.path.basename(a[0])[6:13],)+a[1:] for a in v[::max(1,len(v)//8)]]); S+= [(k,a) for a in v[::max(1,len(v)//3)][:3]]
t=[]
for k,a in S[:16]:
    im=cv2.resize(cv2.imread(a[0]),(336,336)); cv2.putText(im,'%s %s x%.2f s%.2f'%(k[0],k[1],a[1],a[2]),(4,16),0,.5,(0,0,255),1)
    for o in V.find(cv2.imread(a[0]),.03,0,kind=k[0]):
        if o['ok']: x,y,w,h=[int(q*1.5) for q in o['box']]; cv2.rectangle(im,(x,y),(x+w,y+h),(255,0,255),2)
    t.append(im)
while len(t)%4 or not t: t.append(np.zeros((336,336,3),np.uint8))
cv2.imwrite(R+'/work_pick_1222/fp_drive.jpg',np.vstack([np.hstack(t[i:i+4]) for i in range(0,len(t),4)]))
