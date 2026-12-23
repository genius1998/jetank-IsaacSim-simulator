from common import *
import glob,sys
G=r'C:\Users\SSAFY\Downloads\pjt16_mqtt_agv\gui\logs\drive_113645'; o=json.load(open(W+r'\track_drive_113645.json'))
s=[r for r in o if ('11:43:20'<=r[7]<'11:48:50' or '11:49:55'<=r[7]<'11:52:24') and r[4]<.37 and r[6]][::2]
p=torch.tensor([r[1:4] for r in s],dtype=torch.float32,device=dev); b=torch.stack([p[:,0]-CF*torch.cos(p[:,2]),p[:,1]-CF*torch.sin(p[:,2]),p[:,2]],1); t,e,_=label(b); t=t.cpu().numpy(); seg=nets(); im=np.stack([cv2.imread(G+'\\'+r[8]) for r in s])
with torch.no_grad(): M=torch.cat([torch.sigmoid(seg(L.to_input(im[i:i+32],dev))) for i in range(0,len(s),32)])
def cc(m):
    m=m.cpu().numpy()[:,0]; out=[]
    for x in m:
        n,lab,st,_=cv2.connectedComponentsWithStats((x>.3).astype(np.uint8),connectivity=8); k=[j for j in range(1,n) if st[j,1]+st[j,3]>=100 and st[j,4]>=60 and st[j,3]>=25]
        if not k and n>1: k=[1+int(np.argmax(st[1:,4]))]
        out.append(x*cv2.dilate(np.isin(lab,k).astype(np.uint8),np.ones((3,3),np.uint8)))
    return torch.tensor(np.stack(out)[:,None],device=dev)
MC=cc(M); best=None
for f in sys.argv[1:]:
    st=L.MaskSteerNet(1); st.load_state_dict(torch.load(f)); st=st.to(dev).eval()
    for n,m in (('그대로',M),('조각 제거',MC)):
        with torch.no_grad(): a=st(m)[:,0].cpu().numpy()
        d=a-t; g=(np.sign(a)==np.sign(t))[abs(t)>.15].mean(); print('%-18s %-6s 상관 %.2f 중앙 %.3f 90%% %.2f, 같은 쪽 %.0f%% (n %d), 반대로 .15 넘게 %d'%(f,n,np.corrcoef(a,t)[0,1],np.median(abs(d)),np.percentile(abs(d),90),100*g,(abs(t)>.15).sum(),((a*t<0)&(abs(a)>.15)&(abs(t)>.15)).sum()),flush=True); best=(a,m,d)
a,m,d=best; v=[]
for i in np.argsort(-abs(d))[:36:2]:
    x=im[i].copy(); cv2.putText(x,'%.2f gt %.2f %s'%(a[i],t[i],s[i][7][3:]),(3,14),0,.45,(0,0,255),1); v.append(np.vstack([x,cv2.cvtColor((cv2.resize(m[i,0].cpu().numpy(),(224,224))*255).astype(np.uint8),cv2.COLOR_GRAY2BGR)]))
cv2.imwrite('cmp.jpg',np.vstack([np.hstack(v[:9]),np.hstack(v[9:])]))
