from common import *
import time
torch.manual_seed(0); net=L.MaskSteerNet(1).to(dev); net.load_state_dict(torch.load('maskangle_real.pth')); IT=4000; B=128; opt=torch.optim.AdamW(net.parameters(),2e-3,weight_decay=1e-3); sch=torch.optim.lr_scheduler.OneCycleLR(opt,1.5e-3,total_steps=IT); t0=time.time(); S=0
r=lambda *s:torch.rand(*s,device=dev); g=lambda *s:torch.randn(*s,device=dev)
yy,xx=torch.meshgrid(torch.arange(112.,device=dev),torch.arange(112.,device=dev),indexing='ij')
def batch(B):
    i=torch.randint(N,(B,),device=dev); w=r(B)<.35; o=torch.where(w,(r(B)-.5)*.24,g(B)*.035); h=torch.where(w,(r(B)-.5)*1.5,g(B)*.22)
    b=torch.stack([LP[i,0]-o*torch.sin(TH[i]),LP[i,1]+o*torch.cos(TH[i]),TH[i]+h],1); a,_,_=label(b)
    F_,R_,ok=rays(112,cams(B)); q=r(1)<.7; m,mx,my=view(LT[int(q)][None].expand(B,-1,-1,-1),cam_of(b,g(B)*.03),F_,R_,ok&(F_<1.6)); m=m[:,0]
    # 매트 가장자리를 선으로 잘못 찾는 경우 (실물 화면에서 자주 나옴): 일부 구간, 여러 굵기와 세기
    ed=torch.minimum(torch.minimum(mx,1-mx).abs()+1e3*((my<-.01)|(my>1.01)),torch.minimum(my,1-my).abs()+1e3*((mx<-.01)|(mx>1.01))); wd=.004+r(B,1,1)*.02
    c0,c1=r(B,1,1)*112,20+r(B,1,1)*110; part=torch.sigmoid((c1/2-(xx-c0).abs())*.5); em=torch.sigmoid((wd-ed)/.004)*part*(r(B,1,1)*1.3).clamp(max=1)*ok*(F_<1.6)
    m=torch.where(r(B,1,1)<.6,torch.maximum(m,em),m)
    hy=20+r(B,1,1)*25; hz=torch.sigmoid(1.5*(1+r(B,1,1)*1.5-(yy-hy-(xx-56)*(r(B,1,1)-.5)*.6-((xx-56)/56)**2*r(B,1,1)*12).abs()))*torch.sigmoid((8+r(B,1,1)*25-(xx-r(B,1,1)*112).abs())*.5)*r(B,1,1)   # 멀리 있는 물건 가장자리
    m=torch.where(r(B,1,1)<.6,torch.maximum(m,hz),m)
    for k in range(4):     # 그림자·매트 끝 등 잘못 찾은 조각 더하기 / 콘·빛 반사로 지워진 곳
        cx,cy=r(B,1,1)*112,r(B,1,1)*112; an=r(B,1,1)*3.14; l,s=2+r(B,1,1)*(14 if k<3 else 22),1+r(B,1,1)*2.5; u=(xx-cx)*torch.cos(an)+(yy-cy)*torch.sin(an); v=-(xx-cx)*torch.sin(an)+(yy-cy)*torch.cos(an); e=torch.sigmoid(2*(1-torch.sqrt((u/l)**2+(v/s)**2))*s)
        m=torch.where(r(B,1,1)<.3,torch.maximum(m,e*r(B,1,1)),m) if k<2 else torch.where(r(B,1,1)<.25,m*(1-torch.sigmoid(3*(1-torch.sqrt((u/(s*4))**2+(v/(s*4))**2))*s)),m)
    m=m[:,None]
    if r(1)<.5: m=F.avg_pool2d(m,3,1,1)
    elif r(1)<.3: m=F.max_pool2d(m,3,1,1)
    m=torch.sigmoid((m-.5)*(4+r(B,1,1,1)*14)); m=(m*(.85+r(B,1,1,1)*.15)+g(B,1,112,112)*.02).clamp(0,1); return m,a
for it in range(IT):
    m,a=batch(B)
    with torch.autocast('cuda',dtype=torch.float16): p=net(m)[:,0]
    e=F.smooth_l1_loss(p.float(),a,beta=.05,reduction='none')*(1+2*a.abs().clamp(max=1)); l=e.mean(); opt.zero_grad(); l.backward(); opt.step(); sch.step(); S+=(p.float()-a).abs().mean().item() if it%50==0 else 0
    if it%1000==999: print(it+1,'mean abs %.3f rad'%(S/20),'%.0fs'%(time.time()-t0),flush=True); S=0; torch.save(net.state_dict(),'v2_%d.pth'%(it+1)); m0=m

cv2.imwrite('batch.jpg',np.vstack([np.hstack([(m0[i*12+j,0].cpu().numpy()*255).astype(np.uint8) for j in range(12)]) for i in range(5)]))
