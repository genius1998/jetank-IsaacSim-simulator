import sys,glob,os,json,bisect,time,cv2,numpy as np,collections,importlib.util as iu
def ld(n,p): s=iu.spec_from_file_location(n,p); m=iu.module_from_spec(s); s.loader.exec_module(m); return m
O=ld('old','work_ui_1223/pick_vision.before_wb.py'); N=ld('new','agv/pick_vision.py'); C=collections.Counter(); keep=[]; T0=[0,0]
for d in ['work_ui_1223/live2']+sorted(glob.glob('work_pick_1222/tour_*'))+sorted(glob.glob('gui/logs/d*_1*'))+['gui/logs/cam_1222']:
    c=collections.Counter(); S=[]
    if os.path.exists(d+'/state.jsonl'): S=[json.loads(l) for l in open(d+'/state.jsonl',encoding='utf8')]; S=[s for s in S if 'ai_state' in s and 't' in s]
    t=[s['t'] for s in S]
    for f in sorted(glob.glob(d+'/*.jpg')):
        im=cv2.imread(f)
        if im is None or im.shape[0]!=224: continue
        try: s=S[bisect.bisect(t,float(os.path.basename(f)[:-4]))-1]['ai_state'] if S else '?'
        except ValueError: s='?'
        if S and not s.startswith('주행 중'): continue
        a=O.mat_share(im); t0=time.time(); b=N.mat_share(im); T0[0]+=time.time()-t0; T0[1]+=1; ch=N.balance(im) is not im
        c['장']+=1; c['색 되돌림']+=ch; c['옛<.13']+=a<.13; c['새<.13']+=b<.13
        if ch: k=lambda V:{(o['color'],kd) for kd in ('cube','bin') for o in V.find(im,.03,0.,V.COLORS,kd,near=0.,far=.4) if o['ok']}; c.update('옛 '+' '.join(q) for q in k(O)); c.update('새 '+' '.join(q) for q in k(N))
        if b<.13: keep.append((b,f,im))
    print(os.path.basename(d),dict(c),flush=True)
print('ms',1000*T0[0]/T0[1]); print([(round(b,2),f[-35:]) for b,f,_ in keep[::max(1,len(keep)//12)]]); I=[k[2] for k in keep[::max(1,len(keep)//12)]][:12]
I+= [np.zeros((224,224,3),np.uint8)]*(12-len(I)); cv2.imwrite('work_ui_1223/low.png',np.vstack([np.hstack(I[:6]),np.hstack(I[6:12])]))
