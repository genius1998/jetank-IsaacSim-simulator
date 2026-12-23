"""콘 우회 + 픽앤플레이스 전체 가상 시험. 매트 사진 바닥 + 콘 + 큐브/수거함을 그린 가상 카메라, 가상 팔과 바퀴.
주행 모델(road_sim), 콘 모델, 갈림길, 집기 코드는 모두 실제 파일을 그대로 돌린다. 사용: sim.py <시험 번호> [seed]"""
import sys,os,math,json,threading,time as _t,types
W='C:/Users/SSAFY/Downloads/pjt16_mqtt_agv'; HERE=W+'/work_combo_1223'; os.chdir(W+'/work_cone_1222')
sys.path[:0]=[HERE+'/merge/agv',W+'/work_cone_1222']
import numpy as np,cv2,torch
K=float(os.environ.get('FAST',2.0)); R0=_t.time(); rt,rs=_t.time,_t.sleep          # 가상 시간은 K 배 빠르게
vt=types.ModuleType('time'); vt.__dict__.update(_t.__dict__); vt.time=lambda:R0+(rt()-R0)*K; vt.sleep=lambda s:rs(max(0,s)/K)
sys.modules['time']=vt
import pick_vision as V,pick_arm as A,pick_place as PP,drive_pick as DP,auto_drive as AD,diag_route as D,cone_avoid as CA,cone
sys.modules['time']=_t; torch.set_num_threads(2); cv2.setNumThreads(2)
M=W+'/jetank_upload/models'; CAM=[float(v) for v in np.load(M+'/diag_map.npz')['cam']]; cone.C=CAM
tex=cv2.imread('tex_new.png'); ph=cv2.imread('rect.jpg'); g=tex.copy(); m=np.zeros((1000,1000,1),np.float32); m[:,360:]=1; m[:560]=1; m=cv2.GaussianBlur(m,(0,0),8)[...,None]; m[ph.sum(2)<40]=0
g=(np.clip(ph.astype(float)*1.15,0,255)*m+g*.88*(1-m)); FL=np.random.default_rng(5).normal(118,16,(3000,3000,1))*np.ones(3); FL[1000:2000,1000:2000]=g; FL=np.clip(FL,0,255).astype(np.uint8)
v,u=np.mgrid[0:224,0:224].astype(float); F,R,OK=CA.cam_rays(CAM,u,v); OK&=F<2.2
S=2; vv,uu=np.mgrid[0:224*S,0:224*S]; f2,r2=V.ground((uu+.5)/S-.5,(vv+.5)/S-.5); H=V.CAM[6]; RAY=np.stack([f2,-r2,np.full_like(f2,-H)],-1).astype(np.float32)
COL={'red':(60,60,200),'green':(95,150,60),'blue':(170,95,40)}; CX=V.AXIS_TO_CAM
class World:
    k=4.722
    def __init__(s,pose,cubes,bins,cones,seed=0):
        s.g=np.random.default_rng(seed); s.p=list(pose); s.cubes={c:[x,y,.015,math.radians(a)] for c,(x,y,a) in cubes.items()}; s.bins=dict(bins); s.cones=list(cones); s.held=None
        s.q={1:14.6,2:76.,3:-69.9,4:-26.3,5:-29.6}; s.goal=dict(s.q); s.sp={i:100. for i in s.q}; s.lr=(0.,0.); s.t=vt.time(); s.lk=threading.RLock()
        s.vk=s.g.uniform(.135,.155); s.kw=s.g.uniform(1.15,1.6); s.bias=s.g.uniform(-.01,.02); s.low=set(); s.gap=9.; s.hit={}; s.path=[]; s.tint=s.g.uniform(.85,1.0); s.done={}; s.link_ok=True; s.auto=False; s.T0=vt.time()
    def tip(s):
        x,y,z=A.fk(s.q[1],s.q[2],s.q[3]); z-=.018; e=1-.023/max(.05,math.hypot(x,y)); x*=e; y*=e; a=s.p[2]+math.radians(14.6); return s.p[0]+x*math.cos(a)+y*math.sin(a),s.p[1]+x*math.sin(a)-y*math.cos(a),z
    def tick(s):
        with s.lk:
            n=vt.time(); T=min(n-s.t,1.); s.t=n
            while T>1e-6:
                dt=min(T,.03); T-=dt; l,r=s.lr
                v_=s.vk*(l+r)/2; w=s.kw*(l-r)/2+(s.bias*abs(l+r)/.36 if l+r else 0); s.p[2]+=w*dt; s.p[0]+=v_*dt*math.cos(s.p[2]); s.p[1]+=v_*dt*math.sin(s.p[2])
                near=None; t=s.tip()
                if s.held is None:
                    for c,o in s.cubes.items():
                        if math.dist(t,o[:3])<.013: near=c
                for i in s.q:
                    G=s.goal[i]
                    if i==4 and (near or s.held): G=max(G,-40.5)
                    m_=s.sp[i]/s.k*dt; s.q[i]+=max(-m_,min(m_,G-s.q[i]))
                if s.held:
                    o=s.cubes[s.held]; o[:3]=s.tip()
                    if s.q[4]>-35:
                        o[2]=.015
                        for c,b in s.bins.items():
                            if math.hypot(o[0]-b[0],o[1]-b[1])<.035: s.done[s.held]=c; o[2]=.02
                        s.held=None
                elif near and s.q[4]<-40 and s.goal[4]<-44: s.held=near
                if t[2]<.005: s.low.add('집게가 바닥에 닿음')
                if l or r:
                    F_=lambda x,y:float(CA.body_gap(s.p[0],s.p[1],s.p[2],x,y)); cc,ss=math.cos(s.p[2]),math.sin(s.p[2]); B_=lambda x,y:math.hypot(max(-.135-((x-s.p[0])*cc+(y-s.p[1])*ss),((x-s.p[0])*cc+(y-s.p[1])*ss)-.07,0),max(abs(-(x-s.p[0])*ss+(y-s.p[1])*cc)-.0925,0))
                    for x,y in s.cones: s.gap=min(s.gap,(F_ if s.auto else B_)(x,y)-.016)
                    for nme,L,rad in (('수거함',s.bins,.044),('큐브',s.cubes,.015)):
                        for c,o in L.items():
                            if nme=='큐브' and (c==s.held or c in s.done): continue
                            q=B_(o[0],o[1])-rad
                            if q<s.hit.get((nme,c),9): s.hit[nme,c]=q; s.at=getattr(s,'at',{}); s.at[nme,c]=(round(vt.time()-s.T0,1),round(s.p[0],2),round(s.p[1],2),round(math.degrees(s.p[2])),'주행' if s.auto else '다가가기')
            if not s.path or math.hypot(s.p[0]-s.path[-1][0],s.p[1]-s.path[-1][1])>.01: s.path.append((s.p[0],s.p[1]))
    def read(s,i): s.tick(); return s.q[i]+float(s.g.normal(0,.1))
    def info(s,i): return ''
    def move(s,g_,sp):
        with s.lk: s.tick(); s.goal.update(g_); s.sp.update(sp)
    def drive(s,l,r): s.auto=True; s.wheels(l,r)
    def nudge(s,l,r): s.auto=False; s.wheels(l,r)
    def wheels(s,l,r):
        with s.lk: s.tick(); s.lr=(l,r)
    def image(s):
        with s.lk:
            s.tick(); th=s.p[2]-math.radians(s.q[1]-14.6); x=s.p[0]+CX*math.cos(th); y=s.p[1]+CX*math.sin(th); q5=s.q[5]; held=s.held; obj=[(b[0],b[1],0.,.044,.04,c,0.) for c,b in s.bins.items()]+[(o[0],o[1],o[2]-.015,.015,.03,c,o[3]) for c,o in s.cubes.items() if c!=held]
        if q5>-20:
            im=np.full((224,224,3),(205,200,205),np.uint8)
            if held: im[56:112,88:133]=COL[held]
            return im
        c,n=math.cos(th),math.sin(th); im=cv2.remap(FL,((x+F*c-R*n)*1000+1000).astype(np.float32),((y+F*n+R*c)*1000+1000).astype(np.float32),cv2.INTER_LINEAR,borderValue=(110,110,110)); im[~OK]=(70,75,72); L=[]
        for X,Y,z0,h,hh,col,ang in obj:
            dx,dy=X-x,Y-y; f=dx*c+dy*n; r=-dx*n+dy*c
            if -.03<f<1.1 and abs(r)<1.8*f+.12: L.append((math.hypot(f,r),'box',f,r,z0,h,hh,col,ang-th))
        for X,Y in s.cones:
            dx,dy=X-x,Y-y; f=dx*c+dy*n; r=-dx*n+dy*c
            if .015<f<.9 and abs(r)<1.6*f+.05: L.append((math.hypot(f,r),'cone',f,r))
        for o in sorted(L,key=lambda t:-t[0]):
            if o[1]=='cone': cone.draw_cone(im,o[2],o[3],np.random.default_rng(7)); continue
            _,_,f,r,z0,h,hh,col,a=o; e=1.5*h; P=[V.project(max(f+i,.01),r+j,k_) for i in (-e,e) for j in (-e,e) for k_ in (z0,z0+hh)]; U=[float(p[0]) for p in P]; Vv=[float(p[1]) for p in P]
            x0,x1,y0,y1=[int(max(0,min(224,t))) for t in (min(U)-3,max(U)+4,min(Vv)-3,max(Vv)+4)]
            if x1-x0<2 or y1-y0<2: continue
            d=RAY[y0*S:y1*S,x0*S:x1*S]; ca,sa=math.cos(-a),math.sin(-a); RR=np.array([[ca,sa,0],[-sa,ca,0],[0,0,1.]],np.float32); oo=RR@np.array([-f,r,H]); dd=d@RR.T
            with np.errstate(all='ignore'): p=(np.array([-h,-h,z0])-oo)/dd; q=(np.array([h,h,z0+hh])-oo)/dd
            a0=np.minimum(p,q); a1=np.maximum(p,q); tn=a0.max(-1); hit=(tn<a1.min(-1))&(tn>0); big=cv2.resize(im[y0:y1,x0:x1],None,fx=S,fy=S,interpolation=cv2.INTER_NEAREST).astype(np.float32)
            big[hit]=np.array(COL[col],np.float32)*np.array([.75,.6,1.],np.float32)[a0.argmax(-1)[hit]][:,None]; im[y0:y1,x0:x1]=cv2.resize(big,(x1-x0,y1-y0),interpolation=cv2.INTER_AREA)
        return np.clip(im.astype(np.float32)*s.tint+s.g.normal(0,3,im.shape),0,255).astype(np.uint8)
class Cam:
    def __init__(s,w): s.w=w; s.value=w.image(); threading.Thread(target=s.loop,daemon=True).start()
    def loop(s):
        while 1:
            t=vt.time()
            try: s.value=s.w.image()
            except Exception as e: import traceback; traceback.print_exc(file=sys.stdout)
            vt.sleep(max(.005,float(os.environ.get('CAM_DT','.07'))-(vt.time()-t)))
CONES=[(.611,.844),(.692,.848)]
ST=(.155,.40,1.57)
C=dict(
 a=('큐브를 든 채 우회',dict(pose=ST,cubes={'green':(.30,.62,10)},bins={'green':(.45,-.03)},cones=CONES),'green'),
 b=('수거함이 막힌 길 바깥에 있음',dict(pose=ST,cubes={'green':(.30,.62,10)},bins={'green':(1.02,.72)},cones=CONES),'green'),
 c=('빨강 큐브는 막힌 길, 초록은 갈 수 있음',dict(pose=ST,cubes={'green':(.30,.62,10),'red':(1.0,.72,0)},bins={'green':(.45,-.03),'red':(-.02,.45)},cones=CONES),'red,green'),
 d=('콘 없이 빨강 큐브만 정상 경로 위',dict(pose=ST,cubes={'red':(.65,.846,15)},bins={'red':(.45,-.03)},cones=[]),'red'),
 e=('갈림길 바로 앞에서 집기',dict(pose=ST,cubes={'green':(.40,.70,20)},bins={'green':(.45,-.03)},cones=CONES),'green'),
 f=('갈림길을 조금 지난 자리의 큐브',dict(pose=ST,cubes={'green':(.47,.70,0)},bins={'green':(.45,-.03)},cones=CONES),'green'),
 g=('사선 옆(안쪽)에 수거함',dict(pose=ST,cubes={'green':(.30,.62,10)},bins={'green':(.60,.60)},cones=CONES),'green'),
 h=('사선이 끝난 뒤 초록 모서리 근처 큐브',dict(pose=ST,cubes={'blue':(.99,.30,0)},bins={'blue':(-.02,.50)},cones=CONES),'blue'),
 j=('콘과 빨강 큐브가 함께 정상 경로에',dict(pose=ST,cubes={'red':(.74,.835,15),'green':(.30,.62,10)},bins={'red':(-.02,.45),'green':(.45,-.03)},cones=[(.611,.844)]),'green'),
 k=('갈림길 확인 자리를 지나서 출발',dict(pose=(.38,.848,0.),cubes={'blue':(.99,.30,0)},bins={'blue':(-.02,.50)},cones=CONES),'blue'),
 l=('세 색 모두 + 콘',dict(pose=ST,cubes={'green':(.30,.62,10),'blue':(.99,.30,20),'red':(.45,.29,-15)},bins={'green':(.45,-.03),'blue':(-.03,.50),'red':(.0,.80)},cones=CONES),'red,green,blue'),
 m=('두 길에 모두 콘',dict(pose=ST,cubes={'green':(.30,.62,10)},bins={'green':(.45,-.03)},cones=[(.611,.844),(.66,.65)]),'green'),
 i=('콘 없음, 우회 켬',dict(pose=ST,cubes={'green':(.30,.62,10),'blue':(.99,.66,20)},bins={'green':(.45,-.03),'blue':(-.02,.42)},cones=[]),'green,blue'))
def run(k,seed=0,limit=900,rec=True):
    name,kw,colors=C[k]; w=World(seed=seed,**kw); log=[]; res=[]; T0=vt.time()
    def L(s): log.append('%6.1f (%.2f,%.2f,%4.0f) %s'%(vt.time()-T0,w.p[0],w.p[1],math.degrees(w.p[2]),s))
    a=AD.AutoDriver(w.drive,lambda:w.wheels(0,0),dict(main=M+'/road_sim.pth',map=M+'/diag_map.npz',cone=M+'/cone_real.pth'),None,L); cam=Cam(w)
    a._open_camera=lambda:(setattr(a,'camera',cam),setattr(a,'ready',True),(True,''))[2]; a.start()
    while not a.ready and not a.error: _t.sleep(.1)
    if a.error: print(a.error); return
    class I:
        link_ok=True
        def get(s): return cam.value
    if os.environ.get('INJ'):                       # 둘러본 뒤 자리를 일부러 틀리게 만든다
        old=DP.DrivePick._peek; dx=[float(v) for v in os.environ['INJ'].split(',')]
        def bad(self): old(self); q=self.auto.avoid; q.pose=q.pose+0; q.pose[0]+=dx[0]; q.pose[1]+=dx[1]; q.pose[2]+=dx[2]
        DP.DrivePick._peek=bad
    if os.environ.get('POSE'):                      # 사선에서 믿는 자리와 실제 자리를 비교해 적는다
        op=DP.DrivePick._pose; lt=[0]
        def ps(self,img=None):
            q=op(self,img); z=self.auto.avoid
            if z is not None and z.mode=='diag' and vt.time()-lt[0]>2:
                lt[0]=vt.time(); L('[자리] 믿는 카메라 자리 %s'%(None if q is None else '%.2f %.2f %.0f'%(q[0],q[1],math.degrees(q[2]))))
            return q
        DP.DrivePick._pose=ps
    p=DP.DrivePick(I().get,lambda:w.wheels(0,0),lambda ok,m:res.append((ok,m)),a,w.nudge,bus=w,log=L); T0=w.T0=vt.time(); p.start_drive(.03,speed=float(os.environ.get('SPEED','.18')),gain=.10,trim=.15,colors=colors,cone=True); say=''; N=[0,0]; wait_=0
    while p.busy and vt.time()-T0<limit:
        _t.sleep(.05); q=a.avoid.mode
        if a.enabled: N[0]+=1; N[1]+=a.fps
        if '치워' in a.avoid.look_msg and q=='look':
            wait_=wait_ or vt.time()
            if vt.time()-wait_>15: res.append(('치워 달라고 기다림',a.avoid.look_msg)); break
        else: wait_=0
        if q!=say: L('[모드] '+q+' '+a.avoid.look_msg); say=q
    if p.busy: res.append(('시간 끝',p.state)) if not res else 0; p.stop(); _t.sleep(.5)
    a.close(); out=dict(at={'%s %s'%q:z for q,z in getattr(w,'at',{}).items() if w.hit[q]<.01},k=k,seed=seed,name=name,res=res,done=w.done,held=w.held,gap=None if w.gap>8 else round(w.gap*100,1),hit={'%s %s'%q:round(z*100,1) for q,z in w.hit.items() if z<.01},low=sorted(w.low),took=a.avoid.took,t=round(vt.time()-T0),fps=round(N[1]/max(1,N[0])*1,1),path=[[round(x,3),round(y,3)] for x,y in w.path])
    d=HERE+'/merge/out'; os.makedirs(d,exist_ok=True); open('%s/%s%d.log'%(d,k,seed),'w',encoding='utf8').write('\n'.join(log)); json.dump(out,open('%s/%s%d.json'%(d,k,seed),'w',encoding='utf8'),ensure_ascii=False); out.pop('path'); print(json.dumps(out,ensure_ascii=False),flush=True)
if __name__=='__main__': run(sys.argv[1],int(sys.argv[2]) if len(sys.argv)>2 else 0); os._exit(0)
