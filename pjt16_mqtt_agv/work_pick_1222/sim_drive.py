"""달리며 집어서 옮기기 전체를 가상 서보+카메라+곧은 길로 시험. 차체는 명령의 85~115% 만큼 움직인다고 봄"""
import sys,os,math,threading,time
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))); import sim_pick as S
import drive_pick as DP
F=(math.cos(math.radians(14.6)),math.sin(math.radians(14.6)))
def tw(x,y): return (x*F[0]-y*F[1],x*F[1]+y*F[0])
class W(S.W):
    def __init__(s,cube,col,binp,eff=1.,**k):
        s.v=0.; s.om=0.; s.th=0.; s.teff=k.pop('teff',.8); s.c0=math.radians(k.pop('turn',0.)+14.6); s.px=s.py=0.; s.grab=None; s.eff=eff; s.dist=0.; s.t2=time.time(); s.l2=threading.Lock(); super().__init__(tw(*cube),col,None if binp is None else list(tw(*binp)),**k)
    def tick(s):
        with s.l2:
            n=time.time(); dt=n-s.t2; d=s.v*dt*s.eff*DP.M_PER_SPEED; s.t2=n; s.dist+=d
            s.px+=d*math.cos(s.th); s.py+=d*math.sin(s.th); q=s.om*dt*s.teff; s.th+=q; s.ca=s.c0-s.th; c,n_=math.cos(q),math.sin(q)
            for o in ([] if s.held else [s.cube])+([s.bin] if s.bin is not None else [])+getattr(s,'extra',[]): o[0],o[1]=c*o[0]+n_*o[1],c*o[1]-n_*o[0]
            if not s.held: s.cube[0]-=d*F[0]; s.cube[1]-=d*F[1]
            if s.bin is not None: s.bin[0]-=d*F[0]; s.bin[1]-=d*F[1]
        h=s.held; super().tick()
        if s.held and not h: s.grab=(math.degrees(s.c0-s.th-math.radians(s.q[1]))+45)%90-45
    def wheels(s,l,r): s.tick(); s.v=(l+r)/2; s.om=1.5*(r-l)/2
class Loc:
    all_cand=None
    def __init__(s,w): s.w=w
    def _search(s,*a): w=s.w; c=V.AXIS_TO_CAM; return (w.px+c*math.cos(w.th),-w.py-c*math.sin(w.th),-w.th),0.
import pick_vision as V
DP.EDGE={'cube':-9,'bin':-9}; DP.CELLS={c:() for c in DP.ORDER}; DP.STRAIGHTS=(('시험',.25,.4,-1,1),)
class Auto:
    error=''; state='주행 중'; paused=False
    def __init__(s,w): s.w=w; s.enabled=False; s.avoid=Loc(w); s.steer=DP.STEER_ZERO
    def enable(s,sp,*a): s.enabled=True; s.w.wheels(sp,sp)
    def disable(s): s.enabled=False; s.w.wheels(0,0)
    def tune(s,sp,*a): s.w.wheels(sp,sp) if s.enabled else None
def run(name,stop=None,speed=.25,**k):
    w=W(**k); a=Auto(w); st=[]; res=[]; p=DP.DrivePick(w.image,lambda:w.wheels(0,0),lambda ok,m:res.append((ok,m)),a,w.wheels,bus=w,log=st.append); p.start_drive(.03,speed=speed,colors='green'); t=time.time()
    while p.busy:
        w.tick(); time.sleep(.02)
        if stop and time.time()-t>stop: p.stop()
    d='' if w.bin is None or w.held else '수거함 중심과 %.1fcm'%(100*math.hypot(w.cube[0]-w.bin[0],w.cube[1]-w.bin[1]))
    print(name,'|',res,'%.0fs'%(time.time()-t),d,'| 경고',sorted(set(w.low)),'들고 있음',w.held,'집을 때 면과 각도',None if w.grab is None else round(w.grab),'선에서 벗어남 %.1fcm'%(100*w.py),'바퀴',w.v,'마지막 방향 %.1f도'%math.degrees(w.th),'\n    ',[x[7:] for x in st if '기억' in x or '집기 직전' in x or '돌아가' in x or '다가'  in x or '돌' in x or '차체' in x or '둘러' in x or '입구' in x or '정지:' in x or '자리' in x],flush=True)
J=[('바로 놓인 큐브, 왼쪽 수거함 12',dict(cube=(.45,.13),col='green',binp=(1.1,.12))),('40도 돌아간 큐브, 오른쪽 17',dict(cube=(.45,.13),turn=40,col='green',binp=(1.2,-.17))),
('-35도 큐브 옆 18, 왼쪽 24',dict(cube=(.55,.18),turn=-35,col='green',binp=(1.2,.24))),('멀리 26cm 큐브, 오른쪽 30',dict(cube=(.6,.26),turn=20,col='green',binp=(1.2,-.30))),('오른쪽 24cm 큐브, 오른쪽 수거함 32',dict(cube=(.5,-.24),turn=30,col='green',binp=(1.2,-.32))),
('앞에 놓인 -25도 큐브, 도는 양 1.4배',dict(cube=(.6,.0),turn=-25,col='green',binp=(1.2,.2),teff=1.4)),('앞에 놓인 40도 큐브, 도는 양 1.4배',dict(cube=(.6,.0),turn=40,col='green',binp=(1.2,.2),teff=1.4))]
if __name__=='__main__':
    J=[J[int(x)] for x in sys.argv[1:]] or J
    T=[threading.Thread(target=run,args=(n,),kwargs=k) for n,k in J]; [x.start() for x in T]; [x.join() for x in T]
