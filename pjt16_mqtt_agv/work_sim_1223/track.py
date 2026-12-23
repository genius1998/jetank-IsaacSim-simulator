import json,glob,os,sys,time,cv2,numpy as np
sys.path.insert(0,r'..\agv'); from cone_avoid import Localizer,CAM_FWD
z=np.load(r'..\jetank_upload\models\diag_map.npz'); L=Localizer(z['tex'],[float(v) for v in z['cam']],z['loop']); lp=z['loop']; c=L.cand
G=sys.argv[1]; Q=[json.loads(l) for l in open(G+r'\log.jsonl',encoding='utf-8')]; Q=[(r['r'],json.loads(r['d'])) for r in Q if r['t']=='agv/sensing']; qt=np.array([q[0] for q in Q]); ste=np.array([q[1]['ai_steer'] for q in Q])
def glob_(o):
    e=[]; s=slice(None,None,4)
    for k in range(0,len(c),400): _,_,ix,iy=L._px(c[k:k+400],s); e.append(np.minimum(((L.maps[0][0][iy,ix]-o[None,s])**2).sum(2),.3).mean(1))
    return min((L.refine(c[j],o,8) for j in np.argsort(np.concatenate(e))[:8]),key=lambda q:q[1])
out=[]; p=None; ng=0; t0=time.time()
for f in sorted(glob.glob(G+r'\*.jpg')):
    t=float(os.path.basename(f)[:-4]); j=int(abs(qt-t).argmin()); q=Q[j][1]; o=L.observe(cv2.imread(f))
    if p is not None: p2,e=L.refine(p,o,8)
    if p is None or e>.40:
        g=glob_(o); ng+=1
        if p is None or g[1]<e-.03: p2,e=g
    p=p2 if e<.5 else None; out.append([t,*[float(v) for v in p2],float(e),float(np.interp(t,qt,ste)),q['ai_state']+'/'+q['ai_route'],q['time'][11:19]])
json.dump(out,open('track_%s.json'%os.path.basename(G),'w'),ensure_ascii=False)
E=np.array([o[4] for o in out]); print(len(out),'err',np.percentile(E,[10,50,90]).round(3),'전체 탐색',ng,'%.0fs'%(time.time()-t0))
d=np.roll(lp,-1,0)-np.roll(lp,1,0); TH=np.arctan2(d[:,1],d[:,0]); R=[]
for o in out:
    if o[4]>.38 or o[6]!='주행 중/본선': continue
    x,y=o[1]-CAM_FWD*np.cos(o[3]),o[2]-CAM_FWD*np.sin(o[3]); i=int(np.hypot(lp[:,0]-x,lp[:,1]-y).argmin()); R.append((-(x-lp[i,0])*np.sin(TH[i])+(y-lp[i,1])*np.cos(TH[i]),i/len(lp),o[7]))
r=np.array([a[0] for a in R]); print('본선 화면',len(r),'선에서 벗어남(매트 1=1): 절대 중앙 %.3f, 90%% %.3f, 최대 %.3f'%(np.median(abs(r)),np.percentile(abs(r),90),abs(r).max()))
for a,b in (('09:39:02','09:39:54'),('09:39:55','09:41:20'),('09:41:21','09:59')):
    q=np.array([v[0] for v in R if a<=v[2]<=b]); print(a,b,len(q),np.percentile(q,[5,50,95]).round(3) if len(q) else '')
k=sorted(R,key=lambda v:-abs(v[0]))[:6]; print([(round(v[0],3),round(v[1],2),v[2]) for v in k])
o=out; t=np.array([v[0] for v in o]); P=np.array([v[1:4] for v in o]); e=np.array([v[4] for v in o]); th=np.unwrap(P[:,2]); on=np.array([v[6]=='주행 중/본선' for v in o]); si=lambda a,b:np.interp(np.linspace(a,b,9),qt,ste).mean()
def fit(a,b,n=6,dl=0.):
    D=[]
    for i in range(0,len(o)-n):
        j=i+n
        if not(a<=o[i][7] and o[j][7]<=b) or t[j]-t[i]>3.5 or e[i:j+1].max()>.38 or not on[i:j+1].all(): continue
        w=(th[j]-th[i])/(t[j]-t[i]); v=np.hypot(*(P[j,:2]-P[i,:2]))/(t[j]-t[i])
        if abs(w)<1: D.append((si(t[i]-dl,t[j]-dl),w,v))
    if len(D)<20: return print(a,b,'자료 부족',len(D))
    s,w,v=np.array(D).T; k=np.ones(len(s),bool)
    for _ in range(4): c=np.polyfit(s[k],w[k],1); r=w-np.polyval(c,s); k=abs(r)<2.5*r[k].std()
    print(a,b,'지연 %.1f n %d: w = %.2f*(조향 - %.3f), 상관 %.2f 잔차 %.3f 전진 %.4f'%(dl,k.sum(),c[0],-c[1]/c[0],np.corrcoef(s[k],w[k])[0,1],r[k].std(),np.median(v)))
for dl in (0,.3,.6,1.): fit('09:39:10','09:39:54',6,dl); fit('09:39:56','09:59',6,dl)
