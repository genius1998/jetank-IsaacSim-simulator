import json,glob,os,cv2,numpy as np,time,sys
from loc import *; import cal
S=cal.S; C=json.load(open(S+r'\cal.json'))['cam']; tex=cv2.imread(cal.R+r'\materials\ssafy_mat.png'); L=Localizer(tex,C,cal.loop); print('pts',len(L.f),'cand',len(L.cand))
G=sys.argv[1]; I=sorted(glob.glob(G+r'\*.jpg')); T=[float(os.path.basename(i)[:-4]) for i in I]
Q=[json.loads(l) for l in open(G+r'\log.jsonl',encoding='utf-8')]; Q=[(r['r'],json.loads(r['d'])) for r in Q if r['t']=='agv/sensing']
out=[];p=None;tt=[];ng=0
for i,t in zip(I,T):
    j=min(range(len(Q)),key=lambda j:abs(Q[j][0]-t)); q=Q[j][1]
    if q['time'][11:19]<'11:43:20' and '113645' in G: continue
    im=cv2.imread(i); a=time.time(); o=L.obs(im)
    if p is not None: p2,e=L.refine(p,o)
    if p is None or e>.42:
        g=L.globalize(o); ng+=1
        if p is None or g[1]<e-.03: p2,e=g
    tt.append(time.time()-a); p=p2 if e<.5 else None
    out.append([t,*p2,e,q['ai_steer'],q.get('ai_state')=='주행 중',q['time'][11:19],os.path.basename(i)])
E_=np.array([o[4] for o in out]); print(len(out),'err pct',np.percentile(E_,[10,50,90,99]).round(3),'global',ng,'ms',np.median(tt)*1000)
json.dump(out,open(S+'\\track_'+os.path.basename(G)+'.json','w'))
ov=cv2.resize(tex,(900,900)); ov=cv2.copyMakeBorder(ov,150,150,150,150,cv2.BORDER_CONSTANT,value=(110,110,110))
for o in out:
    c=(0,0,255) if o[4]>.42 else ((255,0,255) if o[7]<'11:49' else (0,140,0)); x,y=int(o[1]*900+150),int(o[2]*900+150); cv2.circle(ov,(x,y),2,c,-1)
cv2.imwrite(S+r'\track.jpg',ov)
