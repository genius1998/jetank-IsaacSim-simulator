import numpy as np,math,cal,sys
from plan import *
def run(cones,seed,speed=.18,laps=1.1,see=.50,rec=None):
    rg=np.random.default_rng(seed); pl=Planner(cal.loop); i=rg.integers(pl.n); cs=[int(pl.near(*c)[0]) for c in cones]
    for _ in range(300):
        if all(abs(pl.wrap((k-i)*pl.ds))>.5 for k in cs): break
        i=rg.integers(pl.n)
    x,y=pl.P[i]+pl.N[i]*rg.uniform(-.02,.02); th=pl.TH[i]+rg.uniform(-.15,.15); kw=rg.uniform(1.2,2.0); b=rg.uniform(-.045,.045); vk=rg.uniform(.13,.17); CF=rg.uniform(.065,.12); yo=rg.normal(0,.03)
    known={}; gap=9.; prog=0; li=i; dt=.1; hist=[]; st=0; bias=0.; eb=rg.normal(0,.006,3)*[1,1,2]; ok=True; nrev=0; rv=0; stuck=0; mc=0; cooldown=0; t=0
    while prog<laps*pl.L and t<laps*pl.L/(vk*speed)*2.2:
        t+=dt; cx,cy=x+CF*math.cos(th),y+CF*math.sin(th); new=False
        for j,p in enumerate(cones):
            f=(p[0]-cx)*math.cos(th)+(p[1]-cy)*math.sin(th); r=-(p[0]-cx)*math.sin(th)+(p[1]-cy)*math.cos(th)
            if .03<f<see and -.05-1.35*f<r<.05+1.1*f and j not in known: known[j]=(p[0]+rg.normal(0,.005),p[1]+rg.normal(0,.005)); new=True
        hist.append((cx-CAM_FWD*math.cos(th+yo)+eb[0]+rg.normal(0,.003),cy-CAM_FWD*math.sin(th+yo)+eb[1]+rg.normal(0,.003),th+yo+rg.normal(0,.015))); ex,ey,et=hist[max(0,len(hist)-3)]
        if new or int(t/dt)%5==0: ok=pl.choose(ex,ey,et,list(known.values()))
        s,i,cte=pl.steer(ex,ey,et,speed,bias,pl.cur); i=int(i)
        if ok and rv<=0:
            if abs(cte)<.04: bias=float(np.clip(bias-.10*cte*dt*speed/.18,-.04,.04))
            st+=.5*(float(s)-st); v=vk*speed; w=kw*st+b*speed/.18
        else:
            if rv<=0: rv=.04; nrev+=1; pl.cur=None        # 최소 4 cm 물러남
            v=-vk*speed; w=pl.back(ex,ey,et)*kw/1.5; rv+=v*dt; st=0
        th+=w*dt; x+=v*dt*math.cos(th); y+=v*dt*math.sin(th); prog+=pl.wrap((i-li)*pl.ds); li=i
        for p in cones: gap=min(gap,float(body_gap(x+(CF-CAM_FWD)*math.cos(th),y+(CF-CAM_FWD)*math.sin(th),th,p[0],p[1])))
        if rec is not None: rec.append((x,y,th))
        if t>10: mc=max(mc,abs(float(cte)))
    return gap-.016,prog/pl.L,mc,nrev
L=cal.lay; pl=Planner(cal.loop); st={k:((z[0]+z[2])/2,(z[1]+z[3])/2) for k,z in L['stations'].items()}
on=lambda p: tuple(pl.P[pl.near(*p)[0]])
S={k:[on(st[k])] for k in st}
S.update({'top side arc':[(.49,.212)],'yellow arc in':[(.345,.922)] ,'yellow arc right':[(.66,.745)],'user photo1':[(.501,.213)],'user photo2':[(.150,.612)],'top main':[(.5,.144)],'bottom main left':[(.33,.843)],'bottom main right':[(.68,.838)],
 'corner green-orange':[on((.83,.19))],'corner blue-purple':[on((.18,.2))],'corner red-yellow':[on((.19,.8))],'corner orange-yellow':[on((.83,.78))],
 'orange+green':[on(st['orange']),on(st['green'])],'blue+red':[on(st['blue']),on(st['red'])],'arc+main':[(.49,.212),(.40,.144)],'3 cones':[on(st['orange']),(.5,.144),on(st['red'])]})
S['4 cones']=[on(st[k]) for k in ('orange','green','blue','yellow')]
if __name__=='__main__':
    bad=0;tot=0; N=int(sys.argv[1]) if len(sys.argv)>1 else 5
    for k,c in S.items():
        R=[run(c,s,(.18,.30)[s%2]) for s in range(N)]; g=np.array([r[0] for r in R]); bad+=(g<0).sum(); tot+=N
        print('%-22s gap cm min %5.1f mean %5.1f hit %d/%d lap %.2f cte %.3f back %s'%(k,g.min()*100,g.mean()*100,(g<0).sum(),N,min(r[1] for r in R),max(r[2] for r in R),[r[3] for r in R]),flush=True)
    print('hits',bad,'/',tot)
