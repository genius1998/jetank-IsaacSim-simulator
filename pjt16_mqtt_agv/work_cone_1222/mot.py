import json,numpy as np
o=[r for r in json.load(open('track_drive_113645.json'))]
t=np.array([r[0] for r in o]); P=np.array([r[1:4] for r in o]); e=np.array([r[4] for r in o]); st=np.array([r[5] for r in o]); run=np.array([r[6] for r in o]); hh=[r[7] for r in o]
P[:,2]=np.unwrap(P[:,2])
def seg(a,b,spd):
    D=[]
    for i in range(len(o)-4):
        j=i+4
        if not(a<=hh[i]<=b and hh[j]<=b) or t[j]-t[i]>3.5 or e[i:j+1].max()>.36 or not run[i:j+1].all(): continue
        d=P[j]-P[i]; T=t[j]-t[i]
        if np.hypot(d[0],d[1])>.25 or abs(d[2])>1: continue
        th=(P[i,2]+P[j,2])/2; f=d[0]*np.cos(th)+d[1]*np.sin(th); r=-d[0]*np.sin(th)+d[1]*np.cos(th); D.append((f/T,r/T,d[2]/T,st[i:j+1].mean()))
    D=np.array(D); f,r,w,s=D.T; print(a,b,'n',len(D),'v %.4f+-%.4f'%(np.median(f),f.std()))
    print('  yaw offset with L=.12: %.3f (median)'%np.median((r-.12*w)/np.maximum(f,.01)))
    # r = psi*f + L*w   ;  w = k*s + b
    for _ in range(3):
        A=np.c_[f,w]; c,*_=np.linalg.lstsq(A,r,rcond=None); res=r-A@c; k=np.abs(res)<2.5*res.std(); f,r,w,s=f[k],r[k],w[k],s[k]
    print('  yaw offset %.3f rad  L %.3f m  resid %.4f'%(c[0],c[1],res.std()))
    A=np.c_[s,np.ones_like(s)]; k,*_=np.linalg.lstsq(A,w,rcond=None); print('  w = %.3f*steer + %.4f  resid %.3f corr %.2f'%(k[0],k[1],(w-A@k).std(),np.corrcoef(s,w)[0,1]))
seg('11:44:45','11:48:48',.18); seg('11:49:50','11:52:24',.30); seg('11:52:26','11:56:20',.30)
