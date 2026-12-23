from diag_sim import *
d=D.DiagDriver(M+r'\diag_map.npz',M+r'\cone_real.pth',torch.device('cpu'),False)
P=d.path; print('gap to cone at x', {c:round(float(min(A.body_gap(P[i,0],P[i,1],math.atan2(*(P[i+1]-P[i])[::-1]),c,.845) for i in range(60,440))-.016)*100,1) for c in (.58,.60,.611,.63,.65)})
rng=np.random.default_rng(0)
for c in [(.611,.844),(.75,.838),(.81,.80),(.851,.70),(.851,.65),(.851,.60),(.851,.55)]:
    o=[]
    for (x,y,th) in [(.34,.88,.4),(.36,.88,.36),(.38,.88,.3),(.42,.88,.2)]:
        im=render(x,y,th,[c],rng,np.ones(3)); z=d.find(im,.05); d.pose=np.array([x,y,th]); m=[(math.hypot(a[0]-c[0],a[1]-c[1]),q[2]) for q in z for a in [d._to_mat([tuple(float(w[0]) for w in A.cam_rays(CAM,np.array([q[0]]),np.array([q[1]]))[:2])])[0]]]; o.append(max([round(b,2) for a,b in m if a<.08],default=0))
    print(c,o)
