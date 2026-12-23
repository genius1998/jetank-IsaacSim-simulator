import sys,cv2,numpy as np,cal
sys.path.insert(0,r'C:\Users\SSAFY\Downloads\pjt16_mqtt_agv\agv'); import cone_avoid as A
st=cal.lay['stations']
def fit(Q,pts):
    q=[];b=[]
    K=list(Q); H,_=cv2.findHomography(np.array([np.mean(Q[k],0) for k in K],np.float32),np.array([((st[k][0]+st[k][2])/2,(st[k][1]+st[k][3])/2) for k in K],np.float32))
    for k in K:
        z=st[k]; co=np.array([(z[0],z[1]),(z[2],z[1]),(z[2],z[3]),(z[0],z[3])])
        for a in Q[k]:
            p=cv2.perspectiveTransform(np.array([[a]],np.float32),H)[0,0]; q.append(a); b.append(co[np.hypot(*(co-p).T).argmin()])
    H,_=cv2.findHomography(np.array(q,np.float32),np.array(b,np.float32)); T=lambda p:cv2.perspectiveTransform(np.array([p],np.float32),H)[0]
    print('resid max %.4f'%np.hypot(*(T(q)-np.array(b)).T).max()); return T(pts)
a=fit({'orange':[(892,103),(1052,105),(1053,247),(890,245)],'green':[(498,262),(666,265),(656,418),(482,416)],'purple':[(454,641),(637,641),(621,823),(433,823)],'blue':[(651,857),(841,857),(835,1060),(637,1058)],'yellow':[(1285,455),(1459,459),(1478,621),(1298,618)]},[(1109,332),(1157,373)])
b=fit({'purple':[(364,387),(555,414),(554,608),(363,588)],'green':[(788,450),(946,473),(943,649),(785,634)],'blue':[(116,599),(328,620),(328,824),(115,811)],'orange':[(963,887),(1108,894),(1106,1062),(961,1061)],'yellow':[(579,1315),(745,1305),(742,1490),(577,1509)]},[(785,1394),(870,1392)])
print('사선 위 콘',a.round(3).tolist(),'본선 위 콘',b.round(3).tolist())
def dens(P): P=np.array(P); d=np.r_[0,np.cumsum(np.hypot(*np.diff(P,axis=0).T))]; s=np.arange(0,d[-1],.005); return np.c_[np.interp(s,d,P[:,0]),np.interp(s,d,P[:,1])]
D=dens([(.30,.846),(.495,.845),(.529,.793),(.577,.749),(.693,.617),(.847,.444),(.851,.35),(.851,.30)]); M=dens([(.30,.846),(.70,.846),(.776,.826),(.831,.771),(.851,.696),(.851,.30)])
for n,P,C in (('사선 주행, 본선 콘',D,b),('본선 주행, 사선 콘',M,a)):
    t=np.gradient(P,axis=0); th=np.arctan2(t[:,1],t[:,0]); th=np.convolve(np.pad(th,8,'edge'),np.ones(17)/17,'valid'); g=[A.body_gap(P[:,0],P[:,1],th,*c).min()-.016 for c in C]; print(n,'받침과의 간격(매트 비율)',np.round(g,3))
