from common import *
# 녹화한 실물 화면에서 조향 값이 위치 계산으로 구한 정답 방향과 맞는지
G=r'C:\Users\SSAFY\Downloads\pjt16_mqtt_agv\gui\logs\drive_113645'; o=json.load(open(W+r'\track_drive_113645.json'))
s=[r for r in o if ('11:43:20'<=r[7]<'11:48:50' or '11:49:55'<=r[7]<'11:52:24') and r[4]<.37 and r[6]][::2]
p=torch.tensor([r[1:4] for r in s],dtype=torch.float32,device=dev); b=torch.stack([p[:,0]-CF*torch.cos(p[:,2]),p[:,1]-CF*torch.sin(p[:,2]),p[:,2]],1); t,e,_=label(b)
st=L.MaskSteerNet(1); st.load_state_dict(torch.load(sys.argv[1])); st=st.to(dev).eval(); seg=nets(); A=[];V=[]
for i in range(0,len(s),32):
    im=np.stack([cv2.imread(G+'\\'+r[8]) for r in s[i:i+32]])
    with torch.no_grad(): m=torch.sigmoid(seg(L.to_input(im,dev))); A.append(st(m)[:,0])
a=torch.cat(A); d=(a-t).cpu().numpy(); print('실물 화면',len(s),'상관 %.2f'%np.corrcoef(a.cpu(),t.cpu())[0,1],'차이 중앙 %.3f, 절대 중앙 %.3f, 90%% %.3f'%(np.median(d),np.median(abs(d)),np.percentile(abs(d),90)),'정답 범위',np.percentile(t.cpu(),[5,50,95]).round(2),'모델',np.percentile(a.cpu(),[5,50,95]).round(2),'벗어남',np.percentile(e.cpu(),[5,50,95]).round(3))
n=np.array([-r[5] if 0 else r[5] for r in s]); print('실제 주행 조향과 상관 %.2f'%np.corrcoef(a.cpu(),n)[0,1])
