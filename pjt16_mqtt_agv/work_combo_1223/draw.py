import json,cv2,numpy as np,sys
from PIL import Image,ImageDraw,ImageFont
W='C:/Users/SSAFY/Downloads/pjt16_mqtt_agv'; t=cv2.imread(W+'/work_cone_1222/tex_new.png'); P=130; S=np.full((1000+2*P,1000+2*P,3),225,np.uint8); S[P:P+1000,P:P+1000]=t; S=cv2.addWeighted(S,.55,np.full_like(S,255),.45,0)
q=lambda x,y:(int(x*1000+P),int(y*1000+P))
p=json.load(open('out/l9.json',encoding='utf8'))['path']; cv2.polylines(S,[np.array([q(*a) for a in p])],False,(200,0,160),5,cv2.LINE_AA)
C={'초록':(60,140,40),'파랑':(190,90,20),'빨강':(40,40,200)}; L=[]
for n,c,b in (('초록',(.30,.62),(.45,-.03)),('파랑',(.99,.30),(-.03,.50)),('빨강',(.45,.29),(.0,.80))):
    x,y=q(*c); cv2.rectangle(S,(x-15,y-15),(x+15,y+15),C[n],-1); L.append((x+20,y-14,n+' 큐브')); x,y=q(*b); cv2.rectangle(S,(x-44,y-44),(x+44,y+44),C[n],8); L.append((max(4,x-52),y-76,n+' 수거함'))
for c in ((.611,.844),(.692,.848)): x,y=q(*c); cv2.circle(S,(x,y),18,(0,120,255),-1); cv2.circle(S,(x,y),18,(0,0,0),2)
L.append((q(.60,.88)[0],q(0,.885)[1],'트래픽콘 2개')); im=Image.fromarray(S[...,::-1]); d=ImageDraw.Draw(im); f=ImageFont.truetype('C:/Windows/Fonts/malgunbd.ttf',26)
for x,y,s in L+[(300,1190,'보라색 선: JETANK가 지나간 길 (가상 시험, 세 색 모두 + 콘)')]: d.text((x,y),s,font=f,fill=(20,20,20),stroke_width=3,stroke_fill=(255,255,255))
im.save('combo_path.png')
