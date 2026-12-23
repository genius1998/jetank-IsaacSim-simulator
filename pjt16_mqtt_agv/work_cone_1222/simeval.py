import sys,json,math,cv2,numpy as np,torch,torchvision,glob,os
sys.path.insert(0,r'C:\Users\SSAFY\isaac\repo_light\jetank_isaac'); import sim_linemask as L
G=r'C:\Users\SSAFY\Downloads\pjt16_mqtt_agv\gui\logs\drive_113645'; W=r'C:\Users\SSAFY\isaac'
o=json.load(open('track_drive_113645.json')); lp=np.load('loop_new.npy')
s=[r for r in o if ('11:43:20'<=r[7]<'11:48:50' or '11:49:55'<=r[7]<'11:52:24') and r[4]<.36 and r[6]]
def gt(r,look):
    x,y,th=r[1:4]; d=lp-[x,y]; f=d[:,0]*math.cos(th)+d[:,1]*math.sin(th); q=-d[:,0]*math.sin(th)+d[:,1]*math.cos(th)
    i=int((d**2).sum(1).argmin()); n=len(lp)
    for k in range(n//2):
        j=(i+k)%n
        if np.hypot(*(lp[j]-lp[i]))>look: return math.atan2(q[j],f[j])
GT={k:np.array([gt(r,k) for r in s]) for k in (.12,.2,.3)}
I=np.stack([cv2.imread(G+'\\'+r[8]) for r in s]); dev='cuda'
def run(net,X,post=None):
    out=[]
    with torch.no_grad():
        for b in range(0,len(X),32):
            t=L.to_input(X[b:b+32],dev); out.append((post(net,t) if post else net(t)).float().cpu().numpy())
    return np.concatenate(out)
def res(p):
    m=torchvision.models.resnet18(); m.fc=torch.nn.Linear(512,2); m.load_state_dict({k:v.float() for k,v in torch.load(p,map_location='cpu').items()}); return m.cuda().eval()
def rep(n,a):
    t=GT[.2]; k=np.abs(t)>.15; c=[np.corrcoef(a,GT[z])[0,1] for z in GT]; f=np.polyfit(a,t,1); print('%-22s corr %s sign %.0f%% (n %d) mean %.2f sd %.2f resid %.2f'%(n,np.round(c,2),100*(np.sign(a-np.median(a)+np.median(t))==np.sign(t))[k].mean(),k.sum(),a.mean(),a.std(),np.std(t-np.polyval(f,a))),flush=True)
seg=L.LineSegNet(False); seg.load_state_dict(torch.load(W+r'\repo_light\jetank_models\lighting\lineseg_v3.pth',map_location='cpu')); seg=seg.cuda().eval()
st=L.MaskSteerNet(1); st.load_state_dict(torch.load(W+r'\repo_light\jetank_models\lighting\maskangle_v3.pth',map_location='cpu')); st=st.cuda().eval()
if __name__=='__main__':
    print('frames',len(s),'gt sd',{k:round(float(v.std()),2) for k,v in GT.items()})
    P=r'C:\Users\SSAFY\Downloads\pjt16_mqtt_agv\jetank_upload\models'
    for n,p in (('road_real(실물)',P+r'\road_real.pth'),('main_v2',P+r'\main_v2.pth'),('sim3',W+r'\repo_light\jetank_models\road_following\best_steering_model_xy_sim3.pth'),('sim4_light',W+r'\work\light\sim4_light.pth')):
        a=run(res(p),I); rep(n,np.arctan2(a[:,0],(.5-np.minimum(a[:,1],.45))/2))
    M=run(seg,I,lambda n,t:torch.sigmoid(n(t)))[:,0]; a=run(st,I,lambda n,t:st(torch.sigmoid(seg(t))))[:,0]; rep('linemask v3',a)
    v=[]
    for i in np.linspace(0,len(s)-1,18).astype(int):
        m=cv2.cvtColor((cv2.resize(M[i],(224,224))*255).astype(np.uint8),cv2.COLOR_GRAY2BGR); cv2.putText(m,'%.2f gt %.2f'%(a[i],GT[.2][i]),(4,16),0,.5,(0,255,255),1); v.append(np.vstack([I[i],m]))
    cv2.imwrite('simseg.jpg',np.vstack([np.hstack(v[:9]),np.hstack(v[9:])]))
