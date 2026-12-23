import sys,json,cv2,numpy as np,math,torch,glob,os,time
sys.path.insert(0,r'..\agv'); import diag_route as D
M=r'..\jetank_upload\models'; G=r'..\gui\logs\diag_142144'
d=D.DiagDriver(M+r'\diag_map.npz',M+r'\cone_real.pth',torch.device('cpu'),False)
S=[(r['r'],json.loads(r['d'])) for r in map(json.loads,open(G+r'\log.jsonl',encoding='utf-8')) if r['t']=='agv/sensing']; st=np.array([s[0] for s in S])
for p in sorted(glob.glob(G+r'\*.jpg')):
    t=float(os.path.basename(p)[:-4]); h=time.strftime('%H%M%S',time.localtime(t))
    if not ('142658'<=h<='142708' or '142940'<=h<='142948'): continue
    q=S[int(np.abs(st-t).argmin())][1]; im=cv2.imread(p); o=d.loc.observe(im); a,e=d.loc.refine(np.array([.585,.638,-.91]),o)
    p0=np.array([.585,.638,-.91]); c=d.diag_cand; k=np.hypot(c[:,0]-p0[0],c[:,1]-p0[1])<.22; b,f=d._search(im,c[k],4)
    print(h,'live err',q['ai_err'],'stuck',a.round(2),'%.3f'%e,'search',b.round(2),'%.3f'%f)
