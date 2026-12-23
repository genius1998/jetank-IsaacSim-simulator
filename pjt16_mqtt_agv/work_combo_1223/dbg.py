import sys; sys.argv=['x']; exec(open('loccheck.py',encoding='utf8').read().split("def test(")[0].replace('import sys; sys.argv','import sys;sys.argv'))
F,R,OK=CA.cam_rays(V.CAM,u,v); OK&=F<2.2; cone.C=list(V.CAM)
d=D.DiagDriver(M+'/diag_map.npz',M+'/cone_real.pth',torch.device('cuda'),False,log=lambda s:None); ims=[]
for x,y,a in ((.81,.36,-64),(.82,.35,-66),(.82,.33,-70),(.83,.31,-77),(.83,.40,-60),(.84,.30,-85),(.85,.36,-90),(.76,.14,-156)):
    th=math.radians(a); w=World((x,y,th),{},{'green':(.45,-.03)},[]); im=w.image(); q,e=d._search(im,d.all_cand,4); tx,ty=x+CX*math.cos(th),y+CX*math.sin(th); print((x,y,a),'위치 오차 %.3f %.3f %.0f도 e %.2f'%(q[0]-tx,q[1]-ty,math.degrees((q[2]-th+math.pi)%(2*math.pi)-math.pi),e),[(o['color'],round(o['x'],2),round(o['y'],2),'잘림' if o['part'] else 'ok' if o['ok'] else o['why'],'매트 %.2f,%.2f'%DP.to_mat((tx,ty,th),o['x'],o['y']),DP.on_cell(q,o['x'],o['y'],o['color'])) for o in V.find(im,.03,0.,V.COLORS,'bin',near=.3) if (o['ok'] or o['part'])]); ims.append(im)
cv2.imwrite('dbg.jpg',cv2.resize(np.vstack([np.hstack(ims[:4]),np.hstack(ims[4:])]),None,fx=1.5,fy=1.5))
