import sys,glob,os,time,cv2,collections; from concurrent.futures import ProcessPoolExecutor
R='work_pick_1222/'; f=lambda t:time.strftime('%H:%M:%S',time.localtime(t))
def job(a):
    sys.path.insert(0,a[0]); import pick_vision as V; out=[]
    for g in sorted(glob.glob(R+a[1]+'/*.jpg'))[::a[2]]:
        im=cv2.imread(g); t=float(os.path.basename(g)[:-4])
        for k in ('cube','bin'):
            for o in V.find(im,.03,0,{'green':V.COLORS['green']},k,near=0.,far=.42 if k=='cube' else .48):
                if o['ok']: out.append((g,f(t),k,o['box'],round(o['x']*100),round(o['y']*100)))
    return out
if __name__=='__main__':
    T=['tour_104622','tour_103706','tour_102902','tour_100910','tour_095945','tour_091210','tour_091756','tour_165040']; J=[(p,t,1 if i<4 else 2) for i,t in enumerate(T) for p in ('backup_1223/before_scan45','agv')]
    with ProcessPoolExecutor(12) as e: O=list(e.map(job,J))
    ims=[]
    for i in range(0,len(J),2):
        old=set((x[0],x[2]) for x in O[i]); new=set((x[0],x[2]) for x in O[i+1]); add=[x for x in O[i+1] if (x[0],x[2]) not in old]
        print(J[i][1],'큐브/수거함 화면 수 전',[sum(k==q for _,k in old) for q in('cube','bin')],'후',[sum(k==q for _,k in new) for q in('cube','bin')],'새로',len(add),'사라짐',len(old-new))
        for x in add[::max(1,len(add)//7)][:7]:
            im=cv2.resize(cv2.imread(x[0]),(300,300)); a,b,w,h=[int(q*300/224) for q in x[3]]; cv2.rectangle(im,(a,b),(a+w,b+h),(255,0,255),2); cv2.putText(im,x[1]+' '+x[2]+' %d,%d'%x[4:],(3,18),0,.5,(0,0,255),2); ims.append(im)
    import numpy as np
    while len(ims)%8: ims.append(ims[0]*0)
    cv2.imwrite(R+'z2.jpg',np.vstack([np.hstack(ims[i:i+8]) for i in range(0,len(ims),8)]))
