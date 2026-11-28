"""SSAFY IoT Data 물류로봇 매트 텍스처 생성 (사진을 원근 보정한 뒤 손으로 따낸 좌표, 0~1000 단위)."""
import cv2, numpy as np, json, sys
N = 2048; S = N/1000
LINE_W = 16  # 1000 단위 (매트 2 m 기준 약 3.2 cm)
PATHS = {
 # 바깥 루프 (위 직선 → 오른쪽 → 아래 A → 왼쪽)
 'loop': [(250,148),(330,146),(420,145),(520,144),(620,144),(740,146),(790,158),(826,192),(846,245),(853,320),
          (856,500),(856,650),(852,715),(835,770),(800,808),(745,834),(620,840),(520,842),(400,843),(300,843),(245,842),
          (205,815),(175,775),(160,720),(156,600),(155,450),(155,330),(158,262),(178,203),(208,168),(250,148)],
 # 위쪽 우회 (보라~초록 사이 아래로 처짐)
 'top_dip': [(395,145),(425,160),(455,192),(490,212),(525,210),(560,188),(590,158),(615,145)],
 # 아래쪽 우회 (노랑에서 A와 교차하는 8자)
 'bottom_x': [(232,832),(250,862),(285,900),(345,922),(420,918),(478,893),(515,852),(548,805),(580,770),(630,746),
              (690,745),(745,765),(785,792),(805,808)],
}
SQ = { # (x0,y0,x1,y1), BGR
 'purple':((253,72,402,220),(140,40,95)),
 'green':((600,70,750,220),(140,190,90)),
 'blue':((78,247,232,395),(170,60,10)),
 'orange':((775,418,927,567),(50,120,220)),
 'red':((80,594,230,745),(55,65,215)),
 'yellow':((427,768,575,922),(80,225,240)),
}
def spline(pts, n=24):
    p=np.array(pts,float); closed=np.allclose(p[0],p[-1])
    if closed: p=np.vstack([p[-2],p,p[1]])
    else: p=np.vstack([2*p[0]-p[1],p,2*p[-1]-p[-2]])
    out=[]
    for i in range(1,len(p)-2):
        p0,p1,p2,p3=p[i-1],p[i],p[i+1],p[i+2]
        for t in np.linspace(0,1,n,endpoint=False):
            out.append(0.5*((2*p1)+(-p0+p2)*t+(2*p0-5*p1+4*p2-p3)*t*t+(-p0+3*p1-3*p2+p3)*t**3))
    out.append(p[-2]); return np.array(out)
def draw(base, scale, col=(30,28,28)):
    for k,pts in PATHS.items():
        c=(spline(pts)*scale*16).astype(np.int32)
        cv2.polylines(base,[c],False,col,int(LINE_W*scale),cv2.LINE_AA,shift=4)
if __name__=='__main__':
    out=np.full((N,N,3),(245,246,246),np.uint8)
    for k,(r,c) in SQ.items():
        x0,y0,x1,y1=[int(v*S) for v in r]; out[y0:y1,x0:x1]=c
    # 가운데 글자: 사진에서 따옴
    im=cv2.imread('mat.jpg')
    H=cv2.getPerspectiveTransform(np.float32([[56,1149],[2218,909],[2251,3470],[70,3210]]),np.float32([[0,0],[N,0],[N,N],[0,N]]))
    w=cv2.warpPerspective(im,H,(N,N),flags=cv2.INTER_CUBIC); hsv=cv2.cvtColor(w,cv2.COLOR_BGR2HSV)
    roi=np.zeros((N,N),bool); roi[int(425*S):int(555*S),int(470*S):int(530*S)]=True
    txt=roi&(hsv[...,2]<175)&(hsv[...,0]>95)&(hsv[...,0]<140)
    out[txt]=(125,100,85)
    draw(out,S)
    cv2.imwrite('ssafy_mat.png',out)
    ov=cv2.resize(w,(1000,1000)); draw(ov,1,(0,0,255))
    cv2.imwrite('overlay.png',cv2.addWeighted(cv2.resize(w,(1000,1000)),0.5,ov,0.5,0))
    cv2.imwrite('ssafy_mat_small.png',cv2.resize(out,(800,800),interpolation=cv2.INTER_AREA))
    json.dump({'stations':{k:[v/1000 for v in r] for k,(r,c) in SQ.items()},'paths':PATHS,'line_width':LINE_W/1000},open('mat_layout.json','w'),indent=1)
