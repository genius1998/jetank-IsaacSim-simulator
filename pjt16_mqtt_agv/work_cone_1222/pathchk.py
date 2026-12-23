from diag_sim import *
P=D.diag_path(); im=(g*.8).astype(np.uint8).copy(); cv2.polylines(im,[np.round(P*1000).astype(np.int32)],False,(255,0,255),3); cv2.imwrite('path.jpg',im)
h=np.unwrap(np.arctan2(*np.gradient(P,axis=0).T[::-1])); s=np.hypot(*np.gradient(P,axis=0).T); print('min R %.3f'%(1/np.abs(np.gradient(h)/s)[5:-5].max()))
print({c:round(float(min(A.body_gap(P[i,0],P[i,1],h[i],*c) for i in range(60,620))-.016)*100,1) for c in ((.58,.845),(.611,.844),(.692,.848),(.851,.6),(.851,.65))})
