from cone import *
import sys; sys.path.insert(0,r"C:\Users\SSAFY\Downloads\pjt16_mqtt_agv\agv"); from cone_avoid import cam_rays as rays
o=json.load(open('track_drive_113645.json')); G=r'C:\Users\SSAFY\Downloads\pjt16_mqtt_agv\gui\logs\drive_113645'
sel=[r for r in o if '11:43:20'<=r[7]<'11:52:24' and not '11:48:58'<=r[7]<='11:49:20']; bg=np.stack([cv2.imread(G+'\\'+r[8]) for r in sel]); print('bg',bg.shape)
rng=np.random.default_rng(0)
import cal
def dense(k):
    p=np.array(cal.lay['paths'][k],float)/1000; d=np.r_[0,np.cumsum(np.hypot(*np.diff(p,axis=0).T))]; s=np.arange(0,d[-1],.01); return np.c_[np.interp(s,d,p[:,0]),np.interp(s,d,p[:,1])]
LINE=np.vstack([dense(k) for k in cal.lay['paths']])
REAL=[]        # 진짜 콘 화면 일부(54:15~54:55)만 학습에 넣고 나머지 통과는 확인용으로 남긴다
for a,b,x,y in (('11:54:15','11:54:22',.372,.815),('11:54:42','11:54:46',.853,.41),('11:54:53','11:54:56',.512,.277)):
    for q in o:
        if a<=q[7]<b and q[4]<.42:
            dx,dy=x-q[1],y-q[2]; f=dx*math.cos(q[3])+dy*math.sin(q[3]); rr=-dx*math.sin(q[3])+dy*math.cos(q[3])
            if f>.03: REAL.append((cv2.imread(G+'\\'+q[8]),project(np.array([[f,rr,0]]))[0]))
print('real',len(REAL))
# 선에서 벗어난 자세의 화면: 도면으로 그린다
v_,u_=np.mgrid[0:224,0:224].astype(float); F0,R0_,OK0=rays(C,u_,v_); OK0=OK0&(F0<2.2)
tex=cv2.resize(cv2.imread(cal.R+r'\materials\ssafy_mat.png'),(1000,1000),interpolation=cv2.INTER_AREA).astype(np.float32)
def floor():
    n=cv2.resize(rng.normal(0,1,(60,60,3)).astype(np.float32),(3000,3000),interpolation=cv2.INTER_CUBIC)*rng.uniform(3,22)+rng.normal(0,1,(3000,3000,1)).astype(np.float32)*rng.uniform(2,16); W=n+rng.uniform([40,55,40],[130,140,130]); t=tex.copy(); k=rng.uniform(0,45); W[1000:2000,1000:2000]=t*(235-k)/255+k; return np.clip(W,0,255).astype(np.uint8)
def virtual(n):
    I=[];Q=[]; W=floor()
    for i in range(n):
        if i%150==0: W=floor()
        j=rng.integers(len(cal.loop)); a=cal.loop[(j+3)%len(cal.loop)]-cal.loop[j]; th=math.atan2(a[1],a[0])+rng.normal(0,.55); x,y=cal.loop[j]+rng.normal(0,.09,2)
        if rng.random()<.15: x,y=rng.uniform(-.05,1.05,2); th=rng.uniform(-math.pi,math.pi)
        c,s=math.cos(th),math.sin(th); im=cv2.remap(W,((x+F0*c-R0_*s)*1000+1000).astype(np.float32),((y+F0*s+R0_*c)*1000+1000).astype(np.float32),cv2.INTER_LINEAR,borderValue=(90,95,90)); im[~OK0]=rng.uniform(20,110,3)
        for _ in range(rng.integers(0,4)):   # 매트 밖 물건
            a_=rng.integers(0,224); cv2.rectangle(im,(int(a_),0),(int(a_+rng.integers(10,80)),int(rng.integers(20,75))),tuple(rng.uniform(10,200,3).tolist()),-1)
        if rng.random()<.6: im=cv2.GaussianBlur(im,(0,0),rng.uniform(.4,1.1))
        I.append(im); Q.append([0,x,y,th,0.,0,0,''])
    return I,Q
NR=len(bg); I_,Q_=virtual(4000); bg=np.concatenate([bg,np.stack(I_)]); sel=sel+Q_; print('virtual',len(I_),flush=True)
def make(n):
    X=np.zeros((n,224-TOP,224,3),np.uint8); Y=np.zeros((n,42,56),np.float32); M=np.ones((n,42,56),np.float32); gy,gx=np.mgrid[0:42,0:56]
    for i in range(n):
        ib=rng.integers(NR) if rng.random()<.5 else rng.integers(NR,len(bg)); im=bg[ib].copy(); q=sel[ib]; real=rng.random()<.06; add=[]
        if real: im,c0=REAL[rng.integers(len(REAL))]; im=im.copy(); add=[c0]
        if rng.random()<.5: im=im[:,::-1].copy() if rng.random()<.0 else im
        k=rng.choice([0,1,2,3],p=[.3,.4,.2,.1]); cs=[]
        if q[4]<.42:
            d=LINE-[q[1],q[2]]; F_=d[:,0]*math.cos(q[3])+d[:,1]*math.sin(q[3]); R_=-d[:,0]*math.sin(q[3])+d[:,1]*math.cos(q[3]); ln=np.where((F_>.03)&(F_<.6)&(np.abs(R_)<.45))[0]
        else: ln=[]
        for _ in range(0 if real else k):
            if len(ln) and rng.random()<.6: j=rng.choice(ln); cs.append((F_[j]+rng.normal(0,.01),R_[j]+rng.normal(0,.01)))
            else: cs.append((rng.uniform(.03,.62),rng.uniform(-.38,.3)))
        cs.sort(reverse=True)
        for c in [draw_cone(im,f,r,rng) for f,r in cs]+add:
            if not(0<=c[0]<224 and TOP<=c[1]<232): continue
            x,y=(c[0]+.5)/4-.5,(c[1]-TOP+.5)/4-.5; y=min(y,41.4); Y[i]=np.maximum(Y[i],np.exp(-((gx-x)**2+(gy-y)**2)/2/1.0))
        if rng.random()<.4:       # soft shadow
            q=rng.uniform(0,224,(4,2)).astype(np.int32); s=np.zeros((224,224),np.float32); cv2.fillConvexPoly(s,cv2.convexHull(q),1.); im=(im*(1-cv2.GaussianBlur(s,(0,0),rng.uniform(1,8))[...,None]*rng.uniform(.1,.45))).astype(np.uint8)
        im=np.clip(im.astype(np.float32)*rng.uniform(.6,1.3)*rng.uniform(.88,1.12,3)+rng.normal(0,rng.uniform(0,5),im.shape),0,255).astype(np.uint8)
        if rng.random()<.5: im=cv2.imdecode(cv2.imencode('.jpg',im,[1,int(rng.integers(50,95))])[1],1)
        X[i]=im[TOP:]
    return X,Y
if __name__=='__main__':
    t=time.time(); X,Y=make(20000); print('made',time.time()-t,flush=True)
    a=[X[i] for i in range(24)]; cv2.imwrite('syn.jpg',np.vstack([np.hstack(a[i:i+6]) for i in range(0,24,6)]))
    X=torch.tensor(X).cuda().permute(0,3,1,2); Y=torch.tensor(Y).cuda(); net=Net().cuda(); ep=18; bs=48; torch.backends.cudnn.benchmark=True; sc=torch.amp.GradScaler('cuda'); opt=torch.optim.AdamW(net.parameters(),2e-3,weight_decay=1e-3); n=len(X); sch=torch.optim.lr_scheduler.OneCycleLR(opt,4e-3,total_steps=ep*(n//bs))
    for e in range(ep):
        P=torch.randperm(n,device='cuda'); S=0
        for b in range(n//bs):
            j=P[b*bs:(b+1)*bs]; 
            with torch.autocast('cuda',dtype=torch.float16): z=net(X[j].float()/255-.45)[:,0]
            z=z.float(); y=Y[j]; pr=torch.sigmoid(z); bce=F.binary_cross_entropy_with_logits(z,y,reduction='none'); L=(bce*((pr-y).abs()**2+.0)*4).sum((1,2)).mean()
            opt.zero_grad(); sc.scale(L).backward(); sc.step(opt); sc.update(); sch.step(); S+=L.item()
        torch.save(net.state_dict(),'cone_real.pth'); print(e,'%.4f'%(S/(n//bs)),'%.0fs'%(time.time()-t),flush=True)
    torch.save(net.state_dict(),'cone_real.pth'); print(sum(p.numel() for p in net.parameters()))
