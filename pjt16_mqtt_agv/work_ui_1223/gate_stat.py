import pickle,os,math,collections; r=pickle.load(open(os.path.dirname(os.path.abspath(__file__))+'/gate.pkl','rb'))
G={}
for x in r: G.setdefault(os.path.dirname(x[0]),[]).append((float(os.path.basename(x[0])[:-4]),)+x[1:])
near=lambda a,b,k=.12:math.hypot(a[0]-b[0],a[1]-b[1])<k
for name,rule in (('지금 .43',lambda q,e,g,eg,o,eo:e<.43),('.47',lambda q,e,g,eg,o,eo:e<.47),('.50+같은 곳+차이 .02',lambda q,e,g,eg,o,eo:e<.43 or e<.50 and near(q,g,.08) and eo-e>.02),('.50+차이 .04',lambda q,e,g,eg,o,eo:e<.43 or e<.50 and near(q,g,.08) and eo-e>.04),('.53+차이 .03',lambda q,e,g,eg,o,eo:e<.43 or e<.53 and near(q,g,.08) and eo-e>.03)):
    c=collections.Counter()
    for k,L in G.items():
        L.sort()
        for i,(t,q,e,g,eg,o,eo,m) in enumerate(L):
            # 앞뒤 3초의 확실한 위치(전체 탐색 err<.40)로 진짜 자리를 어림
            n=[y[3] for y in L[max(0,i-8):i+9] if abs(y[0]-t)<3 and y[4]<.40 and y[0]!=t]
            if not n: c['모름']+=1; continue
            x=sum(z[0] for z in n)/len(n); y=sum(z[1] for z in n)/len(n); real=.24<x<.52 and y>.74
            ok=rule(q,e,g,eg,o,eo) and .28<q[0]<.50 and q[1]>.78 and abs(q[2])<.8 and m>.45
            if real: c['갈림길 근처']+=1; c['알아봄']+=ok
            else:
                c['다른 곳']+=1; c['잘못 앎']+=ok and not near((x,y),q,.25)
    print(name,dict(c))
