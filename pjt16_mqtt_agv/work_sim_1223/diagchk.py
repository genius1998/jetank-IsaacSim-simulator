from common import *
import glob,datetime
# 어제 사선 테이프가 붙은 매트에서 정상 주행한 화면(본선)에서 조향 방향
G=r'..\gui\logs\diag_142144'; P=[]
for l in open(G+r'\log.jsonl',encoding='utf-8'):
    r=json.loads(l)
    if r['t']=='agv/sensing':
        d=json.loads(r['d']); P.append((r['r'],d.get('ai_state'),d.get('ai_route'),d.get('ai_steer'),d['time'][11:19]))
T=np.array([p[0] for p in P]); st=L.MaskSteerNet(1); st.load_state_dict(torch.load(sys.argv[1])); st=st.to(dev).eval(); g=nets(); S=[]
for f in sorted(glob.glob(G+r'\*.jpg'))[1200:7600:4]:
    t=float(f.split('\\')[-1][:-4]); i=int(abs(T-t).argmin()); p=P[i]
    if abs(T[i]-t)<.8 and p[1]=='주행 중' and p[2]=='본선' and '14:41'<p[4]<'15:03': S.append((f,p[3],p[4]))
A=[];M=[]
for i in range(0,len(S),32):
    with torch.no_grad(): m=torch.sigmoid(g(L.to_input(np.stack([cv2.imread(q[0]) for q in S[i:i+32]]),dev))); A+=st(m)[:,0].tolist(); M+=list(cv2.resize(x,(224,224)) for x in m[:,0].cpu().numpy())
A=np.array(A); n=np.array([q[1] for q in S]); print(len(A),'분포',np.percentile(A,[2,10,50,90,98]).round(2),'|각|>1:',(abs(A)>1).sum(),'오른쪽 .3 넘게:',(A>.3).sum())
o=np.argsort(-A)[:9]; o=np.r_[o,np.linspace(0,len(A)-1,9).astype(int)]; v=[]
for i in o:
    im=cv2.imread(S[i][0]); cv2.putText(im,'%.2f %s'%(A[i],S[i][2]),(3,14),0,.45,(0,0,255),1); v.append(np.vstack([im,cv2.cvtColor((M[i]*255).astype(np.uint8),cv2.COLOR_GRAY2BGR)]))
cv2.imwrite('diagchk.jpg',np.vstack([np.hstack(v[:9]),np.hstack(v[9:])]))
