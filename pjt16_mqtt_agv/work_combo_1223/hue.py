"""콘 후보 둘레의 색: 진짜 콘 / 큐브와 수거함 / 그 밖"""
import sys; sys.argv=['x']; exec(open('confuse.py',encoding='utf8').read().split("S=collections")[0])
def feat(im,u,v):
    u,v=int(round(u)),int(round(v)); p=im[max(0,v-14):v+4,max(0,u-7):u+8]
    h=cv2.cvtColor(p,cv2.COLOR_BGR2HSV); H,S_,V_=[h[...,i].astype(int) for i in range(3)]; s=(S_>=70)&(V_>=40)
    n=p.shape[0]*p.shape[1]
    return [float((s&(H>=6)&(H<=28)).sum())/n, float((s&((H<=4)|(H>=168))).sum())/n, float((s&(H>=36)&(H<=95)).sum())/n, float((s&(H>95)&(H<=130)).sum())/n]
import pickle
R={'cone':[],'obj':[],'etc':[]}
for tag,G,st in (('콘',[W+'/gui/logs/diag_142144'],2),('집기',[g for g in glob.glob(W+'/work_pick_1222/tour_*')+[W+'/work_pick_1222/success_full_1223']],2)):
    for g in G:
        for p in sorted(glob.glob(g+'/*.jpg'))[::st]:
            im=cv2.imread(p)
            if im is None or im.shape[:2]!=(224,224): continue
            for a,b,q,u,v in cones(im,.18):
                if a>.62: continue
                r=[o for k in ('cube','bin') for o in V.find(im,.03,0.,V.COLORS,k,near=0.3,far=.9) if o['box'][0]-4<u<o['box'][0]+o['box'][2]+4 and o['box'][1]-4<v<o['box'][1]+o['box'][3]+8]
                R['cone' if tag=='콘' and q>.5 else 'obj' if tag!='콘' and r else 'etc' if tag!='콘' else 'cone'].append((feat(im,u,v),q,p,u,v,r[0]['color'] if r else ''))
for k,v in R.items():
    if not v: continue
    a=np.array([x[0] for x in v]); print(k,len(v),'주황/빨강/초록/파랑 백분위 10,50,90'); print(np.round(np.percentile(a,[2,10,50,90,98],axis=0),2))
pickle.dump(R,open('hue.pkl','wb'))
