import sys,glob,os,time,json,cv2,numpy as np; sys.path.insert(0,'agv'); import pick_vision as V
d='work_pick_1222/'+sys.argv[1]; c=sys.argv[2]
S=[json.loads(l) for l in open(d+'/state.jsonl',encoding='utf8')]; st=np.array([s['t'] for s in S]); last=0; m=[]
for g in sorted(glob.glob(d+'/*.jpg')):
    t=float(os.path.basename(g)[:-4]); s=S[abs(st-t).argmin()]
    if '수거함' not in s['pick_state']: continue
    im=cv2.imread(g); o=[x for x in V.find(im,.03,0,{c:V.COLORS[c]},'bin') if x['area']>60]
    k=time.strftime('%M:%S',time.localtime(t))
    if t-last>=1.5:
        last=t; print(k,s['pick_state'][:40],[(round(x['x']*100),round(x['y']*100),'w%.0f'%(x['width']*100),x['area'],x['box'],x['why'] or 'OK') for x in o[:4]])
        v=V.draw(im,o,2); cv2.putText(v,k,(5,20),0,.6,(0,0,255),2); m.append(v)
n=7; m=m[int(sys.argv[4]):int(sys.argv[4])+42] if len(sys.argv)>4 else m[:42]
while len(m)%n: m.append(m[0]*0)
cv2.imwrite(sys.argv[3],np.vstack([np.hstack(m[i:i+n]) for i in range(0,len(m),n)]))
