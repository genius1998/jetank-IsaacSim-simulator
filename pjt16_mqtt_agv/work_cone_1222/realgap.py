import json,math,sys; sys.path.insert(0,r'..\agv'); import cone_avoid as A, cv2, numpy as np, json as J
z=np.load(r'..\jetank_upload\models\diag_map.npz'); cam=[float(v) for v in z['cam']]
t=cv2.resize(cv2.imread('tex_nodiag.png'),(250,250),interpolation=cv2.INTER_AREA); L=A.Localizer(t,cam,z['loop']); G=r'..\gui\logs\drive_113645'
R=[r for r in json.load(open('track_drive_113645.json')) if r[1]>.5 and r[2]>.4 and '11:44:50'<=r[7]<'11:48:48']; B=[]
for r in R:
    p,e=L.refine(np.array(r[1:4]),L.observe(cv2.imread(G+'\\'+r[8])),12)
    if e<.36:
        x,y=p[0]-A.CAM_FWD*math.cos(p[2]),p[1]-A.CAM_FWD*math.sin(p[2])
        for c in ((.691,.616),(.652,.658)): B.append((float(A.body_gap(x,y,p[2],*c))-.016,r[7],c,p.round(2).tolist(),round(e,2)))
for b in sorted(B)[:8]: print(b)
