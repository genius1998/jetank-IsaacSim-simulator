import sys,math,json,cv2,numpy as np,torch,torch.nn.functional as F
W=r'C:\Users\SSAFY\Downloads\pjt16_mqtt_agv\work_cone_1222'; sys.path[:0]=[W,r'C:\Users\SSAFY\isaac\repo_light\jetank_isaac']
import sim_linemask as L, newmap; newmap.R=cv2.imread(W+r'\rect.jpg')
dev='cuda'; CAM=json.load(open(W+r'\cal.json'))['cam']; loop=np.load(W+r'\loop_new.npy'); CF=.085; LOOK=.13
LP=torch.tensor(loop,dtype=torch.float32,device=dev); N=len(loop)
d=np.roll(loop,-1,0)-np.roll(loop,1,0); TH=torch.tensor(np.arctan2(d[:,1],d[:,0]),dtype=torch.float32,device=dev); STEP=float(np.hypot(*(np.roll(loop,-1,0)-loop).T).mean())
def lines(diag):     # 선만 그린 도면 (매트 둘레 0.5 여백 포함 2000px)
    m=np.zeros((2000,2000),np.uint8)
    for P,c in ((loop,True),(newmap.sp(newmap.IN),False),(newmap.sp(newmap.OUT),False),(newmap.sp(newmap.TOP),False))+(((newmap.sp(newmap.DIAG),False),) if diag else ()): cv2.polylines(m,[np.round(P*1000+500).astype(np.int32)],c,255,21)
    return m
LT=torch.tensor(np.stack([lines(0),lines(1)])[:,None],device=dev).float()/255
def rays(n,cam):    # cam: (B,8) -> F,R,ok (B,n,n)
    k=224/n; g=(torch.arange(n,device=dev)+.5)*k-.5; v,u=torch.meshgrid(g,g,indexing='ij'); c=[cam[:,i,None,None] for i in range(8)]; fx,fy,cx,cy,p,r,h,kk=c
    a=(u-cx)/fx; b=(v-cy)/fy; q=torch.sqrt(a*a+b*b+1e-9); th=q*(1+kk*q*q); X=torch.sin(th)*a/q; Y=torch.sin(th)*b/q; Z=torch.cos(th)
    X,Y=X*torch.cos(r)-Y*torch.sin(r),X*torch.sin(r)+Y*torch.cos(r); dn=Y*torch.cos(p)+Z*torch.sin(p); f=Z*torch.cos(p)-Y*torch.sin(p); ok=dn>.04; dn=dn.clamp(min=.04); return h*f/dn,h*X/dn,ok
def view(tex,pose,F_,R_,ok):   # tex (B,C,2000,2000), pose 카메라
    x,y,t=[pose[:,i,None,None] for i in range(3)]; c,s=torch.cos(t),torch.sin(t); mx=x+F_*c-R_*s; my=y+F_*s+R_*c
    return F.grid_sample(tex,torch.stack([(mx+.5)-1,(my+.5)-1],-1),align_corners=False)*ok[:,None],mx,my
def label(b):         # 몸 중심 자세 -> 본선에서 LOOK 앞 점의 방향
    D=torch.cdist(b[:,:2],LP); i=D.argmin(1); idx=(i[:,None]+torch.arange(1,140,device=dev))%N; far=torch.gather(D,1,idx)>LOOK; j=torch.gather(idx,1,far.float().argmax(1,keepdim=True))[:,0]
    a=torch.atan2(LP[j,1]-b[:,1],LP[j,0]-b[:,0])-b[:,2]; a=(a+math.pi)%(2*math.pi)-math.pi; e=-(b[:,0]-LP[i,0])*torch.sin(TH[i])+(b[:,1]-LP[i,1])*torch.cos(TH[i]); return a,e,i
def cam_of(b,yaw=0): return torch.stack([b[:,0]+CF*torch.cos(b[:,2]),b[:,1]+CF*torch.sin(b[:,2]),b[:,2]+yaw],1)
C0=torch.tensor(CAM,dtype=torch.float32,device=dev)
def cams(B): return C0[None]+torch.randn(B,8,device=dev)*torch.tensor([2.5,2.5,2.,3.,.03,.025,.004,.01],device=dev)
def nets():
    P=r'C:\Users\SSAFY\isaac\repo_light\jetank_models\lighting'; s=L.LineSegNet(False); s.load_state_dict(torch.load(P+r'\lineseg_v3.pth',map_location='cpu')); return s.to(dev).eval()
