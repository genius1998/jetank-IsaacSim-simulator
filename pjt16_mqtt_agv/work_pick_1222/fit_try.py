import sys,glob,os,time,cv2,math,numpy as np; sys.path.insert(0,'agv'); import pick_vision as V
def project(f,r,z,cam=V.CAM):
    """카메라 기준 앞 f, 오른쪽 r, 높이 z -> 화면 좌표"""
    fx,fy,cx,cy,p,ro,ch,k=cam; dn=ch-z
    y=dn*math.cos(p)-f*math.sin(p); Z=f*math.cos(p)+dn*math.sin(p); x=r
    x,y=x*math.cos(ro)+y*math.sin(ro),-x*math.sin(ro)+y*math.cos(ro)
    n=np.hypot(x,y)+1e-9; th=np.arctan2(n,Z); q=th.copy()
    for _ in range(4): q=th/(1+k*q*q)
    return cx+fx*q*x/n, cy+fy*q*y/n
B=np.array([(a,b,c) for a in(-.5,.5) for b in(-.5,.5) for c in(0.,1.)])
def outline(f,r,a,s):
    c,n=math.cos(a),math.sin(a); return project(f+s*(B[:,0]*c-B[:,1]*n),r+s*(B[:,0]*n+B[:,1]*c),s*B[:,2])
def fit(im,box,color,s=.03):
    x,y,w,h=box; p=6; x0,y0=max(0,x-p),max(0,y-p); roi=im[y0:y+h+p,x0:x+w+p]; k=3
    hsv=cv2.cvtColor(cv2.resize(roi,None,fx=k,fy=k,interpolation=cv2.INTER_CUBIC),cv2.COLOR_BGR2HSV); m=np.zeros(hsv.shape[:2],bool); hr,sm,vm=V.COLORS[color]
    for lo,hi in hr: m|=(hsv[...,0]>=lo-3)&(hsv[...,0]<=hi+3)
    m=(m&(hsv[...,1]>=sm-10)&(hsv[...,2]>=35)).astype(np.uint8); m=cv2.morphologyEx(m,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
    n,l,st,ce=cv2.connectedComponentsWithStats(m); i=1+st[1:,4].argmax(); m=(l==i).astype(np.uint8); A=int(m.sum()); mc=ce[i]
    def iou(q):
        u,v=outline(q[0],q[1],q[2],s); P=np.stack([(u-x0+.5)*k-.5,(v-y0+.5)*k-.5],1).astype(np.float32); hull=cv2.convexHull(P); t=np.zeros_like(m); cv2.fillConvexPoly(t,np.round(hull*16).astype(np.int32),1,cv2.LINE_AA,4); I=int((t&m).sum()); U=int(t.sum())+A-I
        M=t.sum(); return I/U
    f0,r0=[float(t) for t in V.ground(x0+(mc[0]+.5)/k-.5,y0+(mc[1]+.5)/k-.5,s/2)]; best=[]
    for d in range(0,90,10):
        q=[f0+.003,r0,math.radians(d)]; b=iou(q); st_=.008
        while st_>.0015:
            imp=False
            for j,dl in ((0,st_),(0,-st_),(1,st_),(1,-st_)):
                t=list(q); t[j]+=dl; e=iou(t)
                if e>b: q,b,imp=t,e,True
            if not imp: st_/=2
        best.append((b,q))
    best.sort(key=lambda t:-t[0]); b,q=best[0]; al=[(round(math.degrees(t[1][2])),round(t[0],3)) for t in best]
    st_=math.radians(5)
    while st_>math.radians(1):
        imp=False
        for dl in((0,0,st_),(0,0,-st_),(.002,0,0),(-.002,0,0),(0,.002,0),(0,-.002,0)):
            t=[q[j]+dl[j] for j in range(3)]; e=iou(t)
            if e>b: q,b,imp=t,e,True
        if not imp: st_/=2
    return q,b,al,(f0,r0)
if __name__=='__main__':
    m=[]
    for d,a,b in (('tour_091210','13:04','13:11'),('tour_091756','17:55','18:52'),('tour_091756','19:14','19:20')):
        last=0
        for g in sorted(glob.glob('work_pick_1222/%s/*.jpg'%d)):
            t=float(os.path.basename(g)[:-4]); tt=time.strftime('%M:%S',time.localtime(t))
            if not a<=tt<=b or t-last<.9: continue
            im=cv2.imread(g); o=[z for z in V.find(im,.03,0,{'green':V.COLORS['green']},near=.3) if z['ok']]
            if not o: continue
            last=t; o=o[0]; t0=time.time(); q,i,al,c0=fit(im,o['box'],'green'); dt=time.time()-t0
            print(tt,'r %.1f'%(o['r']*100),'fit 앞%.1f 오른%.1f 각%.0f iou %.3f'%(q[0]*100,q[1]*100,math.degrees(q[2])%90,i),'중심차 앞%+.1f 옆%+.1f'%((q[0]-c0[0])*100,(q[1]-c0[1])*100),al[:4],'%.0fms'%(dt*1000))
            u,v=outline(*q,.03); k=cv2.resize(im,None,fx=4,fy=4,interpolation=cv2.INTER_CUBIC); P=[(int((U+.5)*4),int((W+.5)*4)) for U,W in zip(u,v)]
            for i1 in range(8):
                for i2 in range(i1):
                    if abs(B[i1]-B[i2]).sum()==1: cv2.line(k,P[i1],P[i2],(0,0,255),1)
            x,y,w,h=o['box']; X=int(np.clip((x+w/2)*4,150,896-150)); Y=int(np.clip((y+h/2)*4,150,896-150)); k=k[Y-150:Y+150,X-150:X+150].copy(); cv2.putText(k,'%s %.0f'%(tt,math.degrees(q[2])%90),(5,20),0,.6,(0,0,255),2); m.append(k)
    m=m[:28]
    while len(m)%7: m.append(m[0]*0)
    cv2.imwrite('work_pick_1222/w5.jpg',np.vstack([np.hstack(m[i:i+7]) for i in range(0,len(m),7)]))
