import sys,threading,time,math; sys.path.insert(0,'work_pick_1222'); import sim_drive as S
S.DP.LAP=1.6
class W(S.W):
    """물건이 여러 개: 집은 큐브의 색에 맞춰 '지금' 큐브와 수거함을 바꾼다"""
    def setup(s,things): s.extra=[list(S.tw(x,y))+[k,c] for x,y,k,c in things]; s.d0=0.; s.swap()
    def swap(s):
        e=[t for t in s.extra if t[2]=='cube' and t[3] in s.allow]
        if e: t=min(e,key=lambda t:abs(t[0])); s.extra.remove(t); s.cube=[t[0],t[1],.015]; s.col=t[3]
        s.bin=None
    def tick(s):
        d=s.dist; super().tick(); d=s.dist-d
        for t in getattr(s,'extra',[]): t[0]-=d*S.F[0]; t[1]-=d*S.F[1]
def go(name,things,colors):
    w=W(cube=(9,9),col='red',binp=None); w.allow=colors; w.setup(things); a=S.Auto(w); w.link_ok=True; res=[]; seen=[]; out=[]
    p=S.DP.DrivePick(w.image,lambda:w.wheels(0,0),lambda ok,m:res.append((ok,m)),a,w.wheels,bus=w,log=lambda x:None)
    p.start_drive(.03,speed=.28,colors=colors); t=time.time(); was=False
    while p.busy:
        w.tick()
        if p.state not in seen: seen.append(p.state)
        if was and not w.held:
            b=min((e for e in w.extra if e[2]=='bin'),key=lambda e:math.hypot(e[0]-w.cube[0],e[1]-w.cube[1])); out.append((w.col,'->',b[3],'%.1fcm'%(100*math.hypot(b[0]-w.cube[0],b[1]-w.cube[1])))); w.swap()
        was=w.held
        if time.time()-t>500: p.stop()
        time.sleep(.02)
    print(name,res,'%.0fs'%(time.time()-t),out,'경고',set(w.low),*[x for x in seen if '발견 (앞' in x or '못' in x],sep='\n   ',flush=True)
A=[(.6,.13,'cube','blue'),(1.0,-.17,'bin','green'),(1.35,-.17,'bin','blue'),(1.9,.13,'cube','red'),(2.5,-.17,'bin','red')]
B=[(.6,.13,'cube','red'),(1.1,.13,'cube','green'),(1.6,-.17,'bin','green')]
T=[threading.Thread(target=go,args=x) for x in (('초록만 켬',B,'green'),)]
[x.start() for x in T]; [x.join() for x in T]
