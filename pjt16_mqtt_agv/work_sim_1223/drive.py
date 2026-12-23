from common import *
import sys; sys.path.insert(0,r'..\agv'); from auto_drive import clean_line
# 가상 주행: 매트 색 그림 + 바닥 -> LineSegNet -> 조향 모델 -> 바퀴 -> 이동 (여러 대를 동시에)
def world(s):
    g=np.random.default_rng(s); w=(g.normal(0,1,(2000,2000,1))*g.uniform(3,16)+g.uniform([50,65,50],[140,145,140])).astype(np.float32); t=newmap.make(s%4!=0).astype(np.float32); k=g.uniform(0,40); w[500:1500,500:1500]=t*(235-k)/255+k
    return np.clip(w,0,255)
def run(st,B=24,sp=.18,T=75,mul=1.,seed=0,K=1.2,lat=2,fps=12.):
    torch.manual_seed(seed); seg=SEG; tex=torch.stack([torch.tensor(world(seed*10+i)).to(dev).permute(2,0,1) for i in range(4)]); ti=torch.arange(B,device=dev)%4
    i=(torch.arange(B,device=dev)*N//B); g=lambda *s:torch.randn(*s,device=dev); u=lambda a,b:a+(b-a)*torch.rand(B,device=dev); o=g(B)*.02; b=torch.stack([LP[i,0]-o*torch.sin(TH[i]),LP[i,1]+o*torch.cos(TH[i]),TH[i]+g(B)*.1],1)
    cam=cams(B); F_,R_,ok=rays(224,cam); yaw=g(B)*.03; kw=u(.9,1.6); bias=u(-.05,.05)*sp/.18; vk=u(.13,.17); ton=u(.55,1.1)[:,None,None,None]*(1+.06*g(B,3,1,1)); s=torch.zeros(B,device=dev); buf=[]; lost=0; E=[]; prog=torch.zeros(B,device=dev); off=torch.zeros(B,dtype=torch.bool,device=dev); dt=1/fps; li=i
    vv=torch.arange(224,device=dev)/224-.5
    for k in range(int(T*fps)):
        im=torch.empty(B,3,224,224,device=dev)
        for q in range(4): z=ti==q; im[z]=view(tex[q][None].expand(int(z.sum()),-1,-1,-1),cam_of(b,yaw)[z],F_[z],R_[z],ok[z]&(F_[z]<2.5))[0]
        im=torch.where((ok&(F_<2.5))[:,None],im,torch.full_like(im,75.)); im=(im*ton*(1+.35*u(-1,1)[:,None,None,None]*vv[None,None,None])+3*g(*im.shape)).clamp(0,255); buf.append(im); im=buf[max(0,len(buf)-1-lat)]; buf=buf[-4:]
        with torch.no_grad(),torch.autocast('cuda',dtype=torch.float16):
            x=(im/255-torch.tensor(L.MEAN,device=dev)[:,None,None])/torch.tensor(L.STD,device=dev)[:,None,None]; M=torch.sigmoid(seg(x))[:,0].float().cpu().numpy(); C=[clean_line(q) for q in M]; lost+=sum(q is None for q in C); a=st(torch.tensor(np.stack([np.zeros((112,112),np.float32) if q is None else q for q in C])[:,None],device=dev))[:,0].float()
        want=(.15*sp*2*torch.sin(a.clamp(-1.4,1.4))/LOOK/1.2*mul).clamp(-.9*sp,.9*sp); s=s+.6*(want-s)
        w=kw*s+bias; b=torch.stack([b[:,0]+vk*sp*dt*torch.cos(b[:,2]),b[:,1]+vk*sp*dt*torch.sin(b[:,2]),b[:,2]+w*dt],1); _,e,j=label(b); prog+=((j-li+N//2)%N-N//2)*STEP; li=j; off|=e.abs()>.10
        if k>30: E.append(e)
    E=torch.stack(E); print('선 못 찾은 화면',lost,'속도 %.2f 배율 %.2f: 이탈(>0.10) %d/%d, 평균 벗어남 %.3f, 최대 %.3f, 바퀴 %.2f~%.2f'%(sp,mul,off.sum(),B,E.abs().mean(),E.abs().max(),prog.min()/(N*STEP),prog.max()/(N*STEP)),flush=True); return E
SEG=nets()
if __name__=='__main__':
    import os; st=L.MaskSteerNet(1); st.load_state_dict(torch.load(sys.argv[1])); st=st.to(dev).eval()
    for a in sys.argv[2:]: sp,m,T=map(float,a.split(',')); run(st,sp=sp,mul=m,T=T,seed=int(sp*100+m*10),fps=float(os.environ.get('FPS',12)),lat=int(os.environ.get('LAT',2)))
