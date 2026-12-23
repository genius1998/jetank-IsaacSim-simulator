import pickle,numpy as np,cv2
R=pickle.load(open('hue.pkl','rb'))
for lo,m in ((.10,1.),(.12,1.),(.15,.7),(.08,1.)):
    print(lo,m,{k:'%d/%d 남음'%(sum(x[0][0]>=lo and x[0][0]>=m*x[0][1] and x[0][0]>x[0][2] for x in v),len(v)) for k,v in R.items()}, 'q>.35 cone', '%d/%d'%(sum(x[0][0]>=lo and x[0][0]>=m*x[0][1] for x in R['cone'] if x[1]>.35),sum(x[1]>.35 for x in R['cone'])))
def sheet(sel,fn):
    m=[]
    for i in np.linspace(0,len(sel)-1,min(18,len(sel))).astype(int):
        f,q,p,u,v,c=sel[i]; im=cv2.resize(cv2.imread(p),(336,336)); cv2.rectangle(im,(int(u*1.5)-10,int(v*1.5)-21),(int(u*1.5)+11,int(v*1.5)+6),(0,255,255),1); cv2.putText(im,'%.2f o%.2f r%.2f'%(q,f[0],f[1]),(4,14),0,.45,(0,0,255),1); m.append(im)
    while len(m)%6: m.append(np.zeros_like(m[0]))
    cv2.imwrite(fn,np.vstack([np.hstack(m[i:i+6]) for i in range(0,len(m),6)]))
k=lambda x:x[0][0]>=.10 and x[0][0]>=x[0][1] and x[0][0]>x[0][2]
sheet([x for x in R['cone'] if not k(x)],'h_lost.jpg'); sheet([x for x in R['obj'] if k(x)],'h_objkept.jpg')
