import sys,threading,time; sys.path.insert(0,'work_pick_1222'); import sim_drive as S
def go(name,hold=False,drop=False,**k):
    w=S.W(**k); a=S.Auto(w); w.link_ok=True; st=[]; res=[]; seen=[]
    p=S.DP.DrivePick(w.image,lambda:w.wheels(0,0),lambda ok,m:res.append((ok,m)),a,w.wheels,bus=w,log=st.append)
    if hold: w.held=True; w.q.update({1:14.6,2:0.,3:0.,4:-41.,5:0.}); w.goal=dict(w.q); w.goal[4]=-45.
    p.start_drive(.03,speed=.25); t=time.time()
    while p.busy:
        w.tick()
        if p.state not in seen: seen.append(p.state)
        if drop and '수거함 찾는 중' in p.state and '선 따라' in p.state: drop=False; w.held=False; w.cube=list(S.tw(.9,.13))+[.015]; w.bin[:2]=S.tw(1.6,-.17)
        if time.time()-t>260: p.stop()
        time.sleep(.02)
    seen.append(p.state); n=S.DP.DrivePick(None,None,None); n.state=p.state
    print(name,res,'%.0fs'%(time.time()-t),'이어받기',n.state==p.state,'경고',set(w.low),*seen,sep='\n   ',flush=True)
k=dict(cube=(.6,.13),col='green',binp=(1.2,-.17))
T=[threading.Thread(target=go,args=("놓침",),kwargs=dict(k,drop=True))]
[x.start() for x in T]; [x.join() for x in T]
