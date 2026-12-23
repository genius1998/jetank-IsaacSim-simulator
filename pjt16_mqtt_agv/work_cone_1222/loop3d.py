# 화면까지 만들어 주는 폐루프 시험: 가상 카메라 -> ConeDriver(실제 코드) -> 바퀴 -> 이동
import os,sys,math,json,cv2,numpy as np,torch,time
sys.path.insert(0,r'C:\Users\SSAFY\Downloads\pjt16_mqtt_agv\agv')
import cone_avoid as A, cal
from cone import draw_cone,C
from simp import S
M=r'C:\Users\SSAFY\Downloads\pjt16_mqtt_agv\jetank_upload\models'
tex=cv2.imread(cal.R+r'\materials\ssafy_mat.png'); tex=cv2.resize(tex,(1000,1000),interpolation=cv2.INTER_AREA)
rg0=np.random.default_rng(5); W=rg0.normal(118,16,(3000,3000,1))*np.ones(3); W[1000:2000,1000:2000]=tex; W=np.clip(W,0,255).astype(np.uint8)
v,u=np.mgrid[0:224,0:224].astype(float); F,R,OK=A.cam_rays(C,u,v); OK&=F<2.2
def render(x,y,th,cones,rng,tint):
    c,s=math.cos(th),math.sin(th); mx=((x+F*c-R*s)*1000+1000).astype(np.float32); my=((y+F*s+R*c)*1000+1000).astype(np.float32)
    im=cv2.remap(W,mx,my,cv2.INTER_LINEAR,borderValue=(110,110,110)); im[~OK]=(70,75,72); L=[]
    for p in cones:
        dx,dy=p[0]-x,p[1]-y; f,r=dx*c+dy*s,-dx*s+dy*c
        if .015<f<.75 and abs(r)<1.6*f+.05: L.append((f,r))
    for f,r in sorted(L,reverse=True): draw_cone(im,f,r,np.random.default_rng(7))
    im=im.astype(np.float32)*tint+rng.normal(0,3,im.shape); return np.clip(im,0,255).astype(np.uint8)
ORC=os.environ.get('ORACLE'); import cone
def run(name,seed,speed,laps=1.05,rec=None):
    cones=S[name] if isinstance(name,str) else name; rg=np.random.default_rng(seed); d=A.ConeDriver(M+r'\mat_map.npz',M+r'\cone_real.pth',torch.device('cpu'),False,log=lambda *a:None); pl=d.pl
    cs=[int(pl.near(*c)[0]) for c in cones]; i=rg.integers(pl.n)
    for _ in range(300):
        if all(abs(pl.wrap((k-i)*pl.ds))>.5 for k in cs): break
        i=rg.integers(pl.n)
    x,y=pl.P[i]+pl.N[i]*rg.uniform(-.02,.02); th=pl.TH[i]+rg.uniform(-.1,.1); CF=rg.uniform(.065,.11); yo=rg.normal(0,.025); kw=rg.uniform(1.2,1.9); b=rg.uniform(-.04,.04); vk=rg.uniform(.13,.17); tint=rg.uniform(.7,1.05)*rg.uniform(.94,1.06,3)
    ov=[]; t=0; dt=1/12.; prog=0; li=i; gap=9; st=0; lost=0; E=[]; stop=0; buf=[]; nb=0; pb=False
    while prog<laps*pl.L and t<laps*pl.L/(vk*speed)*1.6:
        cx,cy=x+CF*math.cos(th),y+CF*math.sin(th); vis=[]
        for p in cones:
            a,b_=p[0]-cx,p[1]-cy; f=a*math.cos(th+yo)+b_*math.sin(th+yo); q=-a*math.sin(th+yo)+b_*math.cos(th+yo)
            if .03<f<.6 and abs(q)<.02+.8*f and rg.random()<.8: vis.append(tuple(cone.project(np.array([[f+rg.normal(0,.004),q+rg.normal(0,.004),0]]))[0])+(.9,))
        ov.append(vis)
        if ORC: d.find=lambda im: ov[max(0,len(ov)-2)]
        buf.append(render(cx,cy,th+yo,cones,rg,tint)); l,r,route,state=d.step(buf[max(0,len(buf)-2)],t,speed)
        if d.pose is not None: E.append(math.hypot(d.pose[0]-cx,d.pose[1]-cy))
        lost+=state=='위치 찾는 중'; stop=stop+dt if '자리 없음' in state else 0; bk='물러' in route; nb+=bk and not pb; pb=bk
        if stop>4: break
        v=vk*(l+r)/2; w=kw*(l-r)/2+b*speed/.18*(l+r>0); th+=w*dt; x+=v*dt*math.cos(th); y+=v*dt*math.sin(th); t+=dt; k=int(pl.near(x,y)[0]); prog+=pl.wrap((k-li)*pl.ds); li=k
        for p in cones: gap=min(gap,float(A.body_gap(x+(CF-A.CAM_FWD)*math.cos(th),y+(CF-A.CAM_FWD)*math.sin(th),th,p[0],p[1])))
        if rec is not None: rec.append((x+(CF-A.CAM_FWD)*math.cos(th),y+(CF-A.CAM_FWD)*math.sin(th),th,buf[-1],route,state))
        if len(buf)>4: buf.pop(0)
    return gap-.016,prog/pl.L,lost,np.median(E),np.max(E),nb,stop>4
def f(a):
    torch.set_num_threads(1); k,s=a; return k,s,run(k,s,(.18,.30)[s%2])
if __name__=='__main__':
    from multiprocessing import Pool
    N=int(sys.argv[1]); K=sys.argv[2].split(',') if len(sys.argv)>2 else list(S); J=[(k,s) for k in K for s in range(N)]; Q={}; t0=time.time()
    with Pool(8) as p:
        for k,s,r in p.imap_unordered(f,J): Q.setdefault(k,[]).append((s,)+r)
    h=0
    for k in K:
        q=sorted(Q[k]); g=[a[1]*100 for a in q]; h+=sum(a<0 for a in g); print('%-20s gap cm %s lap %s lost %d locErr %.3f/%.3f back %s stop %s'%(k,np.round(g,1),np.round([a[2] for a in q],2),sum(a[3] for a in q),np.median([a[4] for a in q]),max(a[5] for a in q),[a[6] for a in q],[int(a[7]) for a in q]),flush=True)
    print('contact',h,'/',len(J),'%.0fs'%(time.time()-t0))
