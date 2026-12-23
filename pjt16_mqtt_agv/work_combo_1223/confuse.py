"""실제 녹화에서 콘과 빨강 큐브/수거함을 서로 잘못 보는지. 콘 녹화(큐브 없음), 집기 녹화(콘 없음)"""
import sys,os,glob,cv2,numpy as np,torch,math,collections
W='C:/Users/SSAFY/Downloads/pjt16_mqtt_agv'; sys.path.insert(0,W+'/work_combo_1223/agv')
import pick_vision as V, diag_route as D, cone_avoid as A
M=W+'/jetank_upload/models'; z=np.load(M+'/diag_map.npz'); cam=[float(v) for v in z['cam']]; f=A.ConeFinder(M+'/cone_real.pth',torch.device('cuda'),False)
def cones(im,th): 
    o=[]
    for u,v,p in f(im,th):
        a,b,ok=A.cam_rays(cam,np.array([u]),np.array([v]))
        if ok[0] and a[0]<.75: o.append((float(a[0]),float(b[0]),p,u,v))
    return o
def red(im): return [(k,o) for k in ('cube','bin') for o in V.find(im,.03,0.,V.COLORS,k,near=0.,far=.40) if o['ok']]
S=collections.Counter(); ex=[]
for tag,G in (('콘',[W+'/gui/logs/diag_142144']),('집기',[W+'/work_pick_1222/tour_'+t for t in ('100910','102902','103706','104717','105505','110108')])):
    for g in G:
        for p in sorted(glob.glob(g+'/*.jpg'))[::3 if tag=='콘' else 2]:
            im=cv2.imread(p)
            if im is None or im.shape[:2]!=(224,224): continue
            S[tag,'화면']+=1; c=cones(im,.18); r=red(im)
            if tag=='콘':
                S[tag,'콘 보임(.35)']+=any(q[2]>.35 for q in c)
                for k,o in r:
                    x,y,w,h=o['box']; near=[q for q in c if x-8<q[3]<x+w+8 and y-8<q[4]<y+h+12]
                    S[tag,'%s %s로 봄, 콘 자리 %s'%(o['color'],k,bool(near))]+=1
                    if near or k=='cube': ex.append((p,o['box'],k,o['color'],round(near[0][2],2) if near else 0,o['width']))
            else:
                for q in c:
                    n=[(k,o['color']) for k,o in r if o['box'][0]-8<q[3]<o['box'][0]+o['box'][2]+8 and o['box'][1]-8<q[4]<o['box'][1]+o['box'][3]+12]
                    S[tag,'콘으로 봄 %s, 그 자리의 물체 %s'%('>.35' if q[2]>.35 else '.18~.35',n[0] if n else '없음')]+=1; ex.append((p,(int(q[3])-8,int(q[4])-20,16,24),'cone',str(n[:1]),round(q[2],2),0))
for k,v in sorted(S.items()): print(k,v)
import pickle; pickle.dump(ex,open('ex.pkl','wb'))
for name,sel in (('a',[e for e in ex if e[2]!='cone']),('b',[e for e in ex if e[2]=='cone' and e[4]>.35]),('c',[e for e in ex if e[2]=='cone' and e[4]<=.35])):
    if not sel: continue
    m=[]
    for i in np.linspace(0,len(sel)-1,min(18,len(sel))).astype(int):
        p,b,k,c,q,w=sel[i]; im=cv2.resize(cv2.imread(p),(336,336)); x,y,ww,h=[int(t*1.5) for t in b]; cv2.rectangle(im,(x,y),(x+ww,y+h),(0,255,255),1); cv2.putText(im,'%s %s %.2f'%(k,c,q),(4,14),0,.45,(0,0,255),1); m.append(im)
    while len(m)%6: m.append(np.zeros_like(m[0]))
    cv2.imwrite('conf_%s.jpg'%name,np.vstack([np.hstack(m[i:i+6]) for i in range(0,len(m),6)]))
