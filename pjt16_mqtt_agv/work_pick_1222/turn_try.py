"""옛 코드와 새 코드로 녹화 화면의 큐브 각도를 잰다: 멈춰서 큐브를 가운데 놓고 본 화면만"""
import sys,glob,os,time,cv2; from concurrent.futures import ProcessPoolExecutor
def job(a):
    sys.path.insert(0,a[0]); import pick_vision as V; out=[]
    for g in sorted(glob.glob('work_pick_1222/'+a[1]+'/*.jpg')):
        im=cv2.imread(g); t=time.strftime('%M:%S',time.localtime(float(os.path.basename(g)[:-4])))
        for o in V.find(im,.03,0,V.COLORS,near=.24):
            if o['ok'] and .13<o['r']<.17 and abs(o['y'])<.02 and .02<o['width']<.05: q=V.cube_turn(im,o,.03); out.append((t,o['color'],round(o['x']*100,1),None if q is None else round(q))); break
    return out
if __name__=='__main__':
    T=['tour_105314','tour_103706','tour_102902','tour_100910','tour_095945','tour_091210','tour_091756']; J=[(p,t) for t in T for p in ('backup_1223/before_align','agv')]
    with ProcessPoolExecutor(12) as e: O=list(e.map(job,J))
    for i,j in enumerate(J): print(j[1],'옛' if i%2==0 else '새',len(O[i]),'장, 각도 모름',sum(x[3] is None for x in O[i]),O[i][:45])
