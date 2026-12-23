import cv2,numpy as np,cal,json,sys
from scipy.interpolate import splprep,splev
def sp(P,closed=False,n=400):
    P=np.array(P,float); t,_=splprep(np.vstack([P,P[:1]]).T if closed else P.T,s=0,per=closed,k=3); return np.array(splev(np.linspace(0,1,n,endpoint=not closed),t)).T
def arc(cx,cy,rx,ry,a,b,n=7): t=np.radians(np.linspace(a,b,n)); return [(cx+rx*np.cos(q),cy+ry*np.sin(q)) for q in t]
# 진행 방향: 노랑 -> 주황 -> 초록 -> 보라 -> 파랑 -> 빨강
LOOP=[(.36,.846),(.45,.846),(.55,.846),(.64,.846)]+arc(.700,.696,.151,.150,90,0)+[(.851,.60),(.851,.50),(.851,.40)]+arc(.705,.292,.146,.146,0,-90)+[(.60,.146),(.50,.146),(.40,.146),(.33,.146)]+arc(.300,.296,.144,.150,-90,-180)+[(.156,.40),(.155,.50),(.155,.60),(.157,.68),(.168,.745),(.195,.795),(.240,.830),(.295,.846)]
IN=[(.495,.845),(.528,.792),(.56,.765),(.60,.745),(.65,.738),(.70,.748),(.75,.772),(.803,.808)]
OUT=[(.185,.78),(.215,.825),(.245,.862),(.28,.892),(.32,.912),(.37,.922),(.42,.908),(.46,.883),(.495,.845)]
TOP=[(.41,.148),(.44,.185),(.47,.203),(.505,.209),(.54,.200),(.57,.180),(.60,.148)]
DIAG=[(.529,.792),(.577,.745),(.693,.617),(.847,.444)]
loop=sp(LOOP,True,600)
R=cv2.imread('rect.jpg'); T=cv2.resize(cv2.imread(cal.R+r'\materials\ssafy_mat.png'),(1000,1000),interpolation=cv2.INTER_AREA)
def make(diag=True,W=.021):
    S=4; t=np.full((1000,1000,3),255,np.uint8)
    for k,z in cal.lay['stations'].items():
        a=np.round(np.array(z)*1000).astype(int); c=T[a[1]+8:a[1]+20,a[0]+8:a[0]+20].reshape(-1,3).mean(0); cv2.rectangle(t,(a[0],a[1]),(a[2],a[3]),c.tolist(),-1)
    l=R[425:560,470:545].astype(int); m=(l[...,0]-l[...,2]>35)&(l.sum(2)<480); t[425:560,470:545][m]=(140,100,70)
    big=cv2.resize(t,None,fx=S,fy=S,interpolation=cv2.INTER_NEAREST)
    for P,c in ((loop,True),(sp(IN),False),(sp(OUT),False),(sp(TOP),False))+(((sp(DIAG),False),) if diag else ()): cv2.polylines(big,[np.round(P*1000*S).astype(np.int32)],c,(30,28,28),int(W*1000*S))
    return cv2.resize(big,(1000,1000),interpolation=cv2.INTER_AREA)
if __name__=='__main__':
    t=make(); cv2.imwrite('tex_new.png',t); cv2.imwrite('tex_nodiag.png',make(False)); np.save('loop_new.npy',loop)
    cv2.imwrite('rect3.jpg',np.hstack([t,cv2.addWeighted(R,.5,t,.5,0)]))
    sys.path.insert(0,r'C:\Users\SSAFY\Downloads\pjt16_mqtt_agv\agv'); import cone_avoid as A
    cam=json.load(open('cal.json'))['cam']; o=json.load(open('track_drive_113645.json')); G=r'C:\Users\SSAFY\Downloads\pjt16_mqtt_agv\gui\logs\drive_113645'
    s=[r for r in o if '11:44:50'<=r[7]<'11:48:48'][::3]
    for n,tx in (('old',T),('new',make(False))):
        L=A.Localizer(cv2.resize(tx,(250,250),interpolation=cv2.INTER_AREA),cam,loop); e=[]
        for r in s:
            ob=L.observe(cv2.imread(G+'\\'+r[8])); e.append(L.refine(np.array(r[1:4]),ob,12)[1])
        print(n,len(e),np.percentile(e,[25,50,75,90,97]).round(3))
