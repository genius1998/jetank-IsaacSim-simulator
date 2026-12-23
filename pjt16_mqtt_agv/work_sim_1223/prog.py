# 실제 주행 프로그램(AutoDriver._step)에 녹화 화면을 넣어 조향과 선 잃음 정지를 확인
from common import *
import sys,time,types; sys.path.insert(0,r'..\agv'); import auto_drive as D,torchvision
G=r'..\gui\logs\drive_113645'; o=json.load(open(W+r'\track_drive_113645.json')); s=[r for r in o if '11:43:20'<=r[7]<'11:48:50' and r[4]<.37 and r[6]][::4]
p=torch.tensor([r[1:4] for r in s],dtype=torch.float32,device=dev); b=torch.stack([p[:,0]-CF*torch.cos(p[:,2]),p[:,1]-CF*torch.sin(p[:,2]),p[:,2]],1); t=label(b)[0].cpu().numpy()
n=D.sim_line_net(torch,torchvision,torch.load(r'..\jetank_upload\models\road_sim.pth',map_location='cpu'),torch.device('cuda'),True); A=[]
for r in s:
    with torch.no_grad(): x=L.to_input(cv2.imread(G+'\\'+r[8])[None],dev).half(); A.append(float(n(x)[0,0]))
A=np.array(A); k=np.isfinite(A); g=k&(abs(t)>.15); print('화면',len(A),'선 못 찾음',(~k).sum(),'상관 %.2f'%np.corrcoef(A[k],t[k])[0,1],'같은 쪽 %.0f%% (n %d)'%(100*(np.sign(A[g])==np.sign(t[g])).mean(),g.sum()))
print('조향(왼 -, 오른 +) 각 -.5/0/.5:',[round(D.sim_steer(a,.18,.125,.15),3) for a in (-.5,0,.5)])
with torch.no_grad(): print('빈 화면:',n(L.to_input(np.full((1,224,224,3),235,np.uint8),dev).half()))
