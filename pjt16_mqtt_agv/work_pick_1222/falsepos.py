import sys,glob,os,collections,cv2,numpy as np
R=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0,R+'/agv'); import pick_vision as pv
fs=sorted(glob.glob(R+'/gui/logs/d*_*/*.jpg')); bad=[];C=collections.Counter()
for f in fs:
    im=cv2.imread(f)
    if im is None: continue
    ok=[o for o in pv.find(im) if o['ok']]
    if ok: bad.append((f,im,ok))
    for o in ok: C[o['color']]+=1
print(len(fs),'frames, with detection:',len(bad),dict(C))
pick=[bad[i] for i in np.linspace(0,len(bad)-1,min(12,len(bad))).astype(int)] if bad else []
if pick:
    t=[pv.draw(im,ok,2) for _,im,ok in pick]
    while len(t)%4: t.append(np.zeros_like(t[0]))
    cv2.imwrite(R+'/work_pick_1222/falsepos.jpg',np.vstack([np.hstack(t[i:i+4]) for i in range(0,len(t),4)]))
