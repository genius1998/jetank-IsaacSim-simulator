# 집기 주행 녹화에 콘 찾기를 돌려 오인식 확인 / 콘 주행 녹화에 큐브 찾기를 돌려 오인식 확인
import sys,json,glob,os,bisect,cv2,torch,collections,math
R=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0]=[R+'/agv']; import diag_route as D, pick_vision as V
M=R+'/jetank_upload/models/'; dev=torch.device('cuda' if torch.cuda.is_available() else 'cpu'); d=D.DiagDriver(M+'diag_map.npz',M+'cone_real.pth',dev,False,log=lambda *a:None)
for T in ('tour_110108','tour_100910','tour_102902'):
    S=[json.loads(l) for l in open(R+'/work_pick_1222/%s/state.jsonl'%T,encoding='utf8')]; t=[s['t'] for s in S]; c=collections.Counter(); ex=[]; run=0
    for f in sorted(glob.glob(R+'/work_pick_1222/%s/*.jpg'%T)):
        n=float(os.path.basename(f)[:-4]); i=min(len(S)-1,bisect.bisect(t,n)); s=S[i]
        if not s.get('ai_state','').startswith('주행'): continue
        h=s['pick_state'][:4]; im=cv2.imread(f); c[h,'장']+=1; o=d._see(im)
        if o: c[h,'콘 보임']+=1; ex.append((os.path.basename(f),h,[(round(a,2),round(b,2),round(r[2],2)) for (a,b),r in zip(o,d.raw[1])]))
        nr=any(.02<a<D.NEAR_F and abs(b)<D.NEAR_R for a,b in o); c[h,'바로 앞']+=nr
        q,e=d._search(im,d.all_cand,4)
        if o and e<.47:
            d.pose=q; c[h,'정상 경로 위 콘']+=any(d._dist(d.normal,m)<D.ON_PATH for m in d._to_mat(o))
    print(T,dict(c)); print(ex[:12])
for T in ('drive_113645','diag_142144'):
    c=collections.Counter(); ex=[]
    for f in sorted(glob.glob(R+'/gui/logs/%s/*.jpg'%T))[::6]:
        im=cv2.imread(f); c['장']+=1
        q,e=d._search(im,d.all_cand,4); q=q if e<.47 else None
        for k in ('cube','bin'):
            for o in V.find(im,.03,0.,V.COLORS,k,near=0.,far=.40):
                if o['ok']:
                    c[k,o['color']]+=1
                    if q is not None:
                        x,y=o['x'],o['y']; X=q[0]+(x-V.AXIS_TO_CAM)*math.cos(q[2])+y*math.sin(q[2]); Y=q[1]+(x-V.AXIS_TO_CAM)*math.sin(q[2])-y*math.cos(q[2]); ex.append((os.path.basename(f)[-9:],k,o['color'],round(X,2),round(Y,2)))
    print(T,dict(c)); print(collections.Counter((e[1],e[2],round(e[3],1),round(e[4],1)) for e in ex).most_common(12))
