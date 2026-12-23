import sys,glob,os,time,json,types,cv2,numpy as np,torch,bisect; sys.path[:0]=['agv']; import diag_route as D,drive_pick as P,pick_vision as V
M='jetank_upload/models/'; d=D.DiagDriver(M+'diag_map.npz',M+'cone_real.pth',torch.device('cpu'),False,log=lambda *a:None)
S=[json.loads(x) for x in open('work_ui_1223/live4/state.jsonl',encoding='utf8')]; S=[s for s in S if s['topic']=='agv/sensing']; t=[s['t'] for s in S]
PT=d.path; PT=PT[PT[:,1]>.30]; i0=int(np.hypot(PT[:,0]-.42,PT[:,1]-.88).argmin()); PT=PT[i0:]; print('BODY_W',D.BODY_W,'길',np.round(PT[::max(1,len(PT)//8)],2).tolist())
last=0; tr=P.Track(); seen={}
for f in sorted(glob.glob('work_ui_1223/live4/*.jpg')):
    T=float(os.path.basename(f)[:-4]); h=time.strftime('%H:%M:%S',time.localtime(T))
    if not '15:05:10'<h<'15:10:52' or T-last<.6: continue
    s=S[max(0,bisect.bisect(t,T)-1)]
    if s['ai_state'] in('준비 완료','일시 정지'): continue
    last=T; im=cv2.imread(f); q,e=d._search(im,d.all_cand,4); q=tr.add(tuple(float(v) for v in q) if e<=.47 else None,T)
    if q is None: continue
    for k in ('bin','cube'):
        for o in V.find(im,.03,0.,V.COLORS,k,near=0.,far=.40):
            if not o['ok'] or P.on_cell(q,o['x'],o['y'],o['color']): continue
            X,Y=P.to_mat(q,o['x'],o['y'])
            g=float(np.hypot(PT[:,0]-X,PT[:,1]-Y).min()); r=.05 if k=='bin' else .02
            if g<D.BODY_W+r+.03: print(h,k,o['color'],'매트 (%.2f,%.2f)'%(X,Y),'길까지 %.2f (기준 %.2f)'%(g,D.BODY_W+r),'앞%.0f 옆%.0f'%(o['x']*100,o['y']*100),'내자리 %.2f %.2f %.0f 오차 %.2f'%(q[0],q[1],np.degrees(q[2]),e),s['ai_state'][:14],os.path.basename(f))
