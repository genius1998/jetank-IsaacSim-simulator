import cal,json,cv2,numpy as np
st=cal.lay['stations']; print(st, list(cal.lay['paths']))
im=cv2.imread(r'C:\Users\SSAFY\.claude\uploads\cc6b5a42-e41a-416a-bb2f-d3afc7ff2114\f91ac385-image.png'); im=cv2.resize(im,(1500,2000),interpolation=cv2.INTER_AREA)
Q={'yellow':[(800,407),(990,445),(995,675),(806,660)],'orange':[(219,1006),(509,995),(516,1265),(230,1307)],'green':[(565,1610),(787,1548),(791,1782),(572,1866)],'purple':[(1032,1480),(1182,1438),(1183,1632),(1033,1690)],'blue':[(1202,1200),(1333,1180),(1334,1363),(1205,1397)]}
def c(k): z=st[k]; return ((z[0]+z[2])/2,(z[1]+z[3])/2)
K=list(Q); H,_=cv2.findHomography(np.array([np.mean(Q[k],0) for k in K],np.float32),np.array([c(k) for k in K],np.float32))
for it in range(3):
    A=[];B=[]
    for k in K:
        z=np.array(st[k]); co=np.array([(z[0],z[1]),(z[2],z[1]),(z[2],z[3]),(z[0],z[3])])
        for q in Q[k]:
            p=cv2.perspectiveTransform(np.array([[q]],np.float32),H)[0,0]; j=np.hypot(*(co-p).T).argmin(); A.append(q); B.append(co[j])
    H,_=cv2.findHomography(np.array(A,np.float32),np.array(B,np.float32))
r=cv2.perspectiveTransform(np.array(A,np.float32)[None],H)[0]-np.array(B); print('corner resid',np.hypot(*r.T).round(4))
cp=np.array([(910,550),(868,625),(805,690),(640,905),(385,1235),(405,1250),(380,1225)],np.float32); print(cv2.perspectiveTransform(cp[None],H)[0].round(3))
R=cv2.warpPerspective(im,np.diag([1000,1000,1])@H,(1000,1000)); cv2.imwrite('rect.jpg',R)
T=cv2.resize(cv2.imread(cal.R+r'\materials\ssafy_mat.png'),(1000,1000),interpolation=cv2.INTER_AREA); cv2.imwrite('rect2.jpg',np.hstack([R,cv2.addWeighted(R,.5,T,.5,0)])); np.save('H.npy',H)
