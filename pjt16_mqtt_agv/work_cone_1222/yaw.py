import json,numpy as np
o=json.load(open('track_drive_113645.json')); t=np.array([r[0] for r in o]); P=np.array([r[1:4] for r in o]); e=np.array([r[4] for r in o]); P[:,2]=np.unwrap(P[:,2]); hh=[r[7] for r in o]; run=[r[6] for r in o]
D=[]
for i in range(len(o)-8):
    for k in (6,8):
        j=i+k
        if not '11:44:45'<=hh[i]<='11:52:24' or '11:48:48'<hh[i]<'11:49:50' or t[j]-t[i]>5.5 or e[i:j+1].max()>.37 or not all(run[i:j+1]): continue
        d=P[j]-P[i]; dist=np.hypot(d[0],d[1])
        if dist<.06 or dist>.3 or abs(d[2])>1: continue
        th=P[i:j+1,2].mean(); D.append(((-d[0]*np.sin(th)+d[1]*np.cos(th))/dist,d[2]/dist))
D=np.array(D); print(len(D))
for a,b in ((-6,-3),(-3,-1.5),(-1.5,-.5),(-.5,.5),(.5,1.5),(1.5,4)):
    m=(D[:,1]>=a)&(D[:,1]<b); print('curv %.1f..%.1f n %d  slip angle med %.3f sd %.3f'%(a,b,m.sum(),np.median(D[m,0]) if m.any() else 0,D[m,0].std() if m.any() else 0))
k=np.abs(D[:,1])<5; A=np.c_[np.ones(k.sum()),D[k,1]]
for _ in range(4):
    c=np.linalg.lstsq(A,D[k,0],rcond=None)[0]; r=np.abs(D[:,0]-c[0]-c[1]*D[:,1]); k=r<.12; A=np.c_[np.ones(k.sum()),D[k,1]]
print('yaw',c[0],'L',c[1],k.sum())
