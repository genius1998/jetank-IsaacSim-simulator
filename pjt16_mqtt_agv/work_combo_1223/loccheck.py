import sys; sys.argv=['x']; exec(open('C:/Users/SSAFY/Downloads/pjt16_mqtt_agv/work_combo_1223/sim.py',encoding='utf8').read().split("CONES=[")[0])
def test(tag,cam):
    global F,R,OK
    F,R,OK=CA.cam_rays(cam,u,v); OK&=F<2.2; cone.C=list(cam)
    d=D.DiagDriver(M+'/diag_map.npz',M+'/cone_real.pth',torch.device('cuda'),False,log=lambda s:None); P=np.load(M+'/diag_map.npz')['loop']; T=np.gradient(P,axis=0); E=[];cells=[]
    for i in range(0,len(P),max(1,len(P)//24)):
        th=math.atan2(T[i,1],T[i,0]); w=World((P[i,0],P[i,1],th),{},{},[]); w.tint=.95; im=w.image(); q,e=d._search(im,d.all_cand,4); x,y=P[i,0]+CX*math.cos(th),P[i,1]+CX*math.sin(th); r=(q[0]-x)*math.cos(th)+(q[1]-y)*math.sin(th); l=-(q[0]-x)*math.sin(th)+(q[1]-y)*math.cos(th); E.append((r*100,l*100,math.degrees((q[2]-th+math.pi)%(2*math.pi)-math.pi),e))
        # 색 칸이 어디로 계산되는지
        for o in V.find(im,.03,0.,V.COLORS,'bin',near=0.,far=.48):
            if o['ok']: cells.append((o['color'],DP.on_cell(q,o['x'],o['y'],o['color'])))
    E=np.array(E); good=np.hypot(E[:,0],E[:,1])<20; print(tag,'찾음 %d/%d'%(good.sum(),len(E)),'앞 %.1f±%.1f 옆 %.1f±%.1f 방향 %.1f±%.1f 오차값 %.2f(최대 %.2f)'%(E[good,0].mean(),E[good,0].std(),E[good,1].mean(),E[good,1].std(),E[good,2].mean(),E[good,2].std(),E[good,3].mean(),E[good,3].max()),'색 칸을 칸으로 앎 %d/%d'%(sum(c[1] for c in cells),len(cells)))
test('주행 보정값',CAM); test('집기 보정값',V.CAM)
