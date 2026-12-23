# 학습에 쓰지 않은 11:52:26 이후 실제 화면: 찾은 콘을 매트 좌표로 옮겨 같은 자리에 모이는지 본다
import json,cv2,numpy as np,torch
from cone import *; from loc import rays
o=[r for r in json.load(open('track_drive_113645.json')) if '11:52:26'<=r[7]]
G=r'C:\Users\SSAFY\Downloads\pjt16_mqtt_agv\gui\logs\drive_113645'; net=Net(); net.load_state_dict(torch.load('cone_real.pth',map_location='cpu')); net.eval(); D=[]; H=[]
def detect(im,th=.35):
    with torch.no_grad(): z=torch.sigmoid(net(torch.tensor(im[TOP:]).permute(2,0,1)[None].float()/255-.45))[0,0].numpy()
    m=cv2.dilate(z,np.ones((5,5))); out=[]
    for y,x in zip(*np.where((z==m)&(z>th))):
        y0,y1,x0,x1=max(0,y-1),min(42,y+2),max(0,x-1),min(56,x+2); w=z[y0:y1,x0:x1]; yy,xx=np.mgrid[y0:y1,x0:x1]; cx=(w*xx).sum()/w.sum(); cy=(w*yy).sum()/w.sum()
        out.append(((cx+.5)*4-.5,(cy+.5)*4-.5+TOP,float(z[y,x])))
    return out
if __name__=='__main__':
    a=[]
    for r in o:
        im=cv2.imread(G+'\\'+r[8]); f=im.copy(); hit=0
        for u,v,p in detect(im):
            ff,rr,ok=rays(C,np.array([u]),np.array([v])); 
            if not ok[0] or ff[0]>.7: continue
            x=r[1]+ff[0]*math.cos(r[3])-rr[0]*math.sin(r[3]); y=r[2]+ff[0]*math.sin(r[3])+rr[0]*math.cos(r[3]); D.append((r[7],x,y,p,float(ff[0]),r[4])); cv2.circle(f,(int(u),int(v)),5,(255,0,255),2); hit=1
        cv2.putText(f,r[7][3:],(4,14),0,.45,(0,0,255),1)
        if hit: a.append(f)
    print('frames',len(o),'with det',len(a))
    for d in D: 
        if d[4]<.5: print(d[0][3:],'(%.2f %.2f) p%.2f f%.2f e%.2f'%d[1:],end=' | ')
    print(); a=[a[i] for i in np.linspace(0,len(a)-1,min(54,len(a))).astype(int)]
    while len(a)%9: a.append(a[0]*0)
    cv2.imwrite('val.jpg',np.vstack([np.hstack(a[i:i+9]) for i in range(0,len(a),9)]))
