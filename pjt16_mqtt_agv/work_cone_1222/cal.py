import cv2,numpy as np,json,os,glob,torch,sys
import torch.nn.functional as F
S=os.path.dirname(os.path.abspath(__file__)); R=r'C:\Users\SSAFY\Downloads\jetank-isaacsim-simulator\jetank_gazebo\jetank_gazebo\models\ssafy_mat'
G=r'C:\Users\SSAFY\Downloads\pjt16_mqtt_agv\gui\logs\drive_113645'; dev='cuda' if torch.cuda.is_available() else 'cpu'
tex=cv2.resize(cv2.imread(R+r'\materials\ssafy_mat.png'),(1000,1000),interpolation=cv2.INTER_AREA)
# replace print colours by the measured real ones
E=2000; T=np.full((E,E,3),(118,115,118),np.uint8); T[500:1500,500:1500]=tex      # covers -0.5..1.5
Tt=torch.tensor(T,device=dev).float().permute(2,0,1)[None]/255
def blur(t,s):
    return F.interpolate(F.avg_pool2d(t,s,s),size=(E//2,E//2),mode='bilinear')
lay=json.load(open(R+r'\mat_layout.json')); sys.path.insert(0,R)
def spline(pts,n=24):
    p=np.array(pts,float); p=np.vstack([p[-2],p,p[1]]); o=[]
    for i in range(1,len(p)-2):
        a,b,c,d=p[i-1:i+3]
        for t in np.linspace(0,1,n,endpoint=False): o.append(.5*(2*b+(c-a)*t+(2*a-5*b+4*c-d)*t*t+(3*b-a-3*c+d)*t**3))
    return np.array(o)
loop=spline(lay['paths']['loop'])[::-1]/1000     # travel direction
# cam params: fx,fy,cx,cy,pitch,roll,h   pose: x,y,th (camera ground point, map coords y down, th = heading, right = +90deg clockwise on screen)
def ground(cam,uv):
    fx,fy,cx,cy,p,r,h,k=cam
    a=(uv[:,0]-cx)/fx; b=(uv[:,1]-cy)/fy; q=torch.sqrt(a*a+b*b+1e-9); th=q*(1+k*q*q)
    X=torch.sin(th)*a/q; Y=torch.sin(th)*b/q; Z=torch.cos(th)
    X,Y=X*torch.cos(r)-Y*torch.sin(r),X*torch.sin(r)+Y*torch.cos(r)
    down=Y*torch.cos(p)+Z*torch.sin(p); fwd=Z*torch.cos(p)-Y*torch.sin(p)
    ok=down>0.05; d=torch.clamp(down,min=.05)
    return h*fwd/d, h*X/d, ok      # forward, right
def sample(tex,pose,f,r):
    x=pose[:,0:1]+f*torch.cos(pose[:,2:3])-r*torch.sin(pose[:,2:3]); y=pose[:,1:2]+f*torch.sin(pose[:,2:3])+r*torch.cos(pose[:,2:3])
    g=torch.stack([x-.5,y-.5],-1)[:,None]          # -0.5..1.5 -> -1..1
    return F.grid_sample(tex.expand(len(pose),-1,-1,-1),g,align_corners=False,padding_mode='border')[:,:,0]
def feat(c):      # brightness-robust: chroma + luminance
    l=c.mean(1,keepdim=True); return torch.cat([(c-l)*2.0,l],1)
if __name__=='__main__':
    t0=float(sys.argv[1]) if len(sys.argv)>1 else 0
    I=sorted(glob.glob(G+r'\*.jpg')); rec=[json.loads(l) for l in open(G+r'\log.jsonl',encoding='utf-8')]
    ss=[(r['r'],json.loads(r['d'])) for r in rec if r['t']=='agv/sensing']
    a=[r for r,q in ss if '11:44:50'<=q['time'][11:19]<='11:48:45']; I=[i for i in I if a[0]<=float(os.path.basename(i)[:-4])<=a[-1]]
    I=[I[k] for k in np.linspace(0,len(I)-1,40).astype(int)]
    im=np.stack([cv2.imread(i) for i in I]); X=torch.tensor(im,device=dev).float().permute(0,3,1,2)/255
    v,u=torch.meshgrid(torch.arange(80,206,6),torch.arange(4,222,6),indexing='ij'); uv=torch.stack([u.flatten(),v.flatten()],1).float().to(dev)
    def at(X,uv): return F.grid_sample(X,(uv/111.5-1)[None,None].expand(len(X),-1,-1,-1),align_corners=True)[:,:,0]
    Xb=F.avg_pool2d(X,5,1,2); obs=feat(at(Xb,uv)*1.25)
    cand=[]
    cum=np.r_[0,np.cumsum(np.hypot(*np.diff(loop,axis=0).T))]
    for s in np.linspace(0,cum[-1],90,endpoint=False):
        i=np.searchsorted(cum,s)%(len(loop)-1); d=loop[(i+3)%len(loop)]-loop[i-3]; th=np.arctan2(d[1],d[0])
        for off in (-.08,-.04,0,.04):
            for dt in np.linspace(-.6,.6,9): cand.append((loop[i][0]-off*np.sin(th),loop[i][1]+off*np.cos(th),th+dt))
    cand=torch.tensor(np.array(cand),device=dev).float(); tb=blur(Tt,16); best=None
    # coarse camera + pose search
    for fx in (85,100,115):
        for p in (.35,.5,.65):
            for h in (.06,.09,.12):
                cam=torch.tensor([fx,fx*1.331,112,112,p,0,h,0.],device=dev); f,r,ok=ground(cam,uv); ok=ok&(f<1.2)
                P=feat(sample(tb,cand,f[None],r[None])); tot=0; idx=[]
                for n in range(len(obs)):
                    e=((P-obs[n:n+1])**2).sum(1); e=torch.where(ok[None],e.clamp(max=.3),torch.tensor(.12,device=dev)).mean(1); j=e.argmin(); tot+=e[j].item(); idx.append(j.item())
                if best is None or tot<best[0]: best=(tot,(fx,p,h),idx,cam); print('%.3f'%(tot/len(obs)),fx,p,h,flush=True)
    cam=best[3].clone().requires_grad_(True); pose=cand[best[2]].clone().requires_grad_(True); gain=torch.ones(len(I),3,1,device=dev,requires_grad=True)
    v,u=torch.meshgrid(torch.arange(74,212,3),torch.arange(2,223,3),indexing='ij'); uv=torch.stack([u.flatten(),v.flatten()],1).float().to(dev)
    sc=torch.tensor([10,10,10,10,.1,.05,.01,.05],device=dev); dz=torch.zeros(8,device=dev,requires_grad=True); cam0=cam.detach()
    for lv,(b,kb) in enumerate(((16,7),(8,5),(4,3),(2,1))):
        tb=blur(Tt,b); obs0=at(F.avg_pool2d(X,kb,1,kb//2),uv); opt=torch.optim.Adam([{'params':[dz],'lr':.03/(lv+1)},{'params':[pose],'lr':.004/(lv+1)},{'params':[gain],'lr':.02}])
        for it in range(500):
            c=cam0+dz*sc; f,r,ok=ground(c,uv); m=(ok&(f<1.1))[None]
            P=sample(tb,pose,f[None].expand(len(pose),-1),r[None].expand(len(pose),-1)); e=((P-obs0*gain)**2).sum(1); e=e/(e+.05)
            e=torch.where(m,e,torch.full_like(e,.35)); L=e.mean(); opt.zero_grad(); L.backward(); opt.step()
        print(lv,'loss %.4f'%L.item(),(cam0+dz*sc).detach().cpu().numpy().round(3),flush=True)
    per=e.mean(1).detach().cpu().numpy(); print('per-frame',per.round(2))
    C=(cam0+dz*sc).detach(); json.dump(dict(cam=C.tolist(),pose=pose.detach().tolist(),files=I,err=per.tolist()),open(S+r'\cal.json','w'))
    vv,uu=torch.meshgrid(torch.arange(224),torch.arange(224),indexing='ij'); f,r,ok=ground(C,torch.stack([uu.flatten(),vv.flatten()],1).float().to(dev)); rows=[]
    for n in range(0,40,4):
        P=sample(Tt,pose[n:n+1].detach(),f[None],r[None])[0].T.reshape(224,224,3).cpu().numpy(); P[~(ok&(f<1.5)).reshape(224,224).cpu().numpy()]=0; rows.append(np.vstack([im[n],(P*255).astype(np.uint8)]))
    cv2.imwrite(S+r'\cal.jpg',np.vstack([np.hstack(rows[:5]),np.hstack(rows[5:])]))
