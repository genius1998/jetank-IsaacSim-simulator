from val import *
import sys
R=json.load(open('track_drive_113645.json'))
def go(a,b,th):
    n=0;on=[]
    for r in R:
        if not a<=r[7]<b: continue
        im=cv2.imread(G+'\\'+r[8]); n+=1
        for u,v,p in detect(im,th):
            f,rr,ok=rays(C,np.array([u]),np.array([v])); f,rr=f[0],rr[0]; x=r[1]+f*math.cos(r[3])-rr*math.sin(r[3]); y=r[2]+f*math.sin(r[3])+rr*math.cos(r[3])
            if ok[0] and f<.6 and -.02<x<1.02 and -.02<y<1.02: on.append((r[7][3:],round(x,2),round(y,2),round(p,2),round(f,2)))
    return n,on
for a,b,t in (('11:44:50','11:48:48','no cone'),('11:52:28','11:52:36','orange cone'),('11:52:36','11:54:14','unseen'),('11:55:50','11:56:20','unseen2')):
    n,on=go(a,b,.35); print(t,'frames',n,'det',len(on)); print(*on[:40])
