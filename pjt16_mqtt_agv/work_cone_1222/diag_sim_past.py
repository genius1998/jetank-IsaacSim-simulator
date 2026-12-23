# 갈림길 폐루프 시험: 실물 사진을 바닥으로 쓴 가상 카메라 -> DiagDriver + road_real(실제 코드) -> 이동
import os,sys,math,json,cv2,numpy as np,torch
W=r'C:\Users\SSAFY\Downloads\pjt16_mqtt_agv'; sys.path.insert(0,W+r'\agv')
import cone_avoid as A, diag_route as D
from cone import draw_cone
M=W+r'\jetank_upload\models'; CAM=[float(v) for v in np.load(M+r'\diag_map.npz')['cam']]
import cone; cone.C=CAM
tex=cv2.imread('tex_new.png'); ph=cv2.imread('rect.jpg'); g=tex.copy(); m=np.zeros((1000,1000,1),np.float32); m[:,360:]=1; m[:560]=1; m=cv2.GaussianBlur(m,(0,0),8)[...,None]; m[ph.sum(2)<40]=0
g=(np.clip(ph.astype(float)*1.15,0,255)*m+g*.88*(1-m))
rg0=np.random.default_rng(5); FL=rg0.normal(118,16,(3000,3000,1))*np.ones(3); FL[1000:2000,1000:2000]=g; FL=np.clip(FL,0,255).astype(np.uint8)
v,u=np.mgrid[0:224,0:224].astype(float); F,R,OK=A.cam_rays(CAM,u,v); OK&=F<2.2
def render(x,y,th,cones,rng,tint):
    c,s=math.cos(th),math.sin(th); im=cv2.remap(FL,((x+F*c-R*s)*1000+1000).astype(np.float32),((y+F*s+R*c)*1000+1000).astype(np.float32),cv2.INTER_LINEAR,borderValue=(110,110,110)); im[~OK]=(70,75,72); L=[]
    for p in cones:
        dx,dy=p[0]-x,p[1]-y; f,r=dx*c+dy*s,-dx*s+dy*c
        if .015<f<.9 and abs(r)<1.6*f+.05: L.append((f,r))
    for f,r in sorted(L,reverse=True): draw_cone(im,f,r,np.random.default_rng(7))
    return np.clip(im.astype(np.float32)*tint+rng.normal(0,3,im.shape),0,255).astype(np.uint8)
S={'none':[], 'photo normal x2':[(.611,.844),(.692,.848)],'photo diag x2':[(.691,.616),(.652,.658)],'n .60':[(.60,.846)],'n .65':[(.65,.846)],'n .75':[(.75,.838)],'n corner':[(.81,.80)],'n .85,.70':[(.851,.70)],'n .85,.60':[(.851,.60)],'both':[(.65,.846),(.691,.616)]}
def run(name,seed,speed=.18,rec=None,net=[None]):
    import torchvision
    if net[0] is None:
        q=torchvision.models.resnet18(weights=None); q.fc=torch.nn.Linear(512,2); q.load_state_dict({k:v.float() for k,v in torch.load(M+r'\road_real.pth',map_location='cpu').items()}); net[0]=q.eval()
    mean=torch.tensor([.485,.456,.406])[:,None,None]; std=torch.tensor([.229,.224,.225])[:,None,None]
    cones=S[name]; rg=np.random.default_rng(seed); logs=[]; d=D.DiagDriver(M+r'\diag_map.npz',M+r'\cone_real.pth',torch.device('cpu'),False,log=lambda s:logs.append(s))
    x,y,th=.155+rg.uniform(-.02,.02),.60,1.57+rg.uniform(-.12,.12); CF=rg.uniform(.070,.10)
    if seed%2: th=rg.uniform(.75,1.0); x=.25-CF*math.cos(th)+rg.uniform(-.01,.01); y=rg.uniform(.845,.875)-CF*math.sin(th)   # 실물 기록과 같은 진입 자세
    x,y,th=(.46-CF+rg.uniform(-.03,.08),.86+rg.uniform(-.01,.01),rg.uniform(-.1,.15)); yo=rg.normal(0,.02); kw=rg.uniform(.7,1.3); b=rg.uniform(-.02,.035); vk=rg.uniform(.115,.145); tint=rg.uniform(.75,1.05)*rg.uniform(.95,1.05,3)
    t=0; dt=1/7.; st=0; gap=9; buf=[]; route=''; R_=set(); stopt=0; E=[]; via=''; end='timeout'
    while t<110*.18/speed:
        cx,cy=x+CF*math.cos(th),y+CF*math.sin(th); im=render(cx,cy,th+yo,cones,rg,tint); buf.append(im); im=buf[max(0,len(buf)-2)]
        r=d.step(im,t,speed)
        if r is None:
            with torch.no_grad(): q=net[0](((torch.tensor(im).permute(2,0,1).float()/255-mean)/std)[None])[0].numpy()
            lim=.75*speed; w_=max(-lim,min(lim,math.atan2(q[0]+.15,(.5-q[1])/2)*(.15 if speed>.25 else .10))); st+=.6*(w_-st); l,rr=speed+st,speed-st; route,state='본선','주행 중'
        else: l,rr,route,state=r; st=0 if l==rr==0 else st
        if d.pose is not None: E.append(math.hypot(d.pose[0]-cx,d.pose[1]-cy))
        if route=='사선 경로': via='DIAG'
        stopt=stopt+dt if l==rr==0 else 0
        if stopt>6: end='stop:'+state; break
        v=vk*(l+rr)/2; w=kw*(l-rr)/2+b*speed/.18*(l+rr>0); th+=w*dt; x+=v*dt*math.cos(th); y+=v*dt*math.sin(th); t+=dt
        for p in cones: gap=min(gap,float(A.body_gap(x+(CF-A.CAM_FWD)*math.cos(th),y+(CF-A.CAM_FWD)*math.sin(th),th,p[0],p[1])))
        if rec is not None: rec.append((x,y,th,im,route,state))
        if y<.25 and x<.62: end='done'; break
        if not(-.05<x<1.05 and y<1.05): end='off mat'; break
        if len(buf)>4: buf.pop(0)
    return via or 'normal',end,(gap-.016)*100,float(np.max(E)) if E else -1,round(x,2),round(y,2),round(t)
def f(a): torch.set_num_threads(1); return a+run(*a)
if __name__=='__main__':
    from multiprocessing import Pool
    N=int(sys.argv[1]); K=sys.argv[2].split("|") if len(sys.argv)>2 else list(S); Q={}
    with Pool(8) as p:
        for r in p.imap_unordered(f,[(k,s,(.18,.30)[s%4>1]) for k in K for s in range(N)]): Q.setdefault(r[0],[]).append(r[1:2]+r[3:])
    for k in K:
        print('==',k)
        for r in sorted(Q[k]): print('  s%d %-6s %-28s gap %5.1fcm locErr %.3f end(%.2f,%.2f) %ds'%r)
