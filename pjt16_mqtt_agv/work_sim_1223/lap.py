from common import *
import glob
s=torch.load(r'..\jetank_upload\models\road_sim.pth'); st=L.MaskSteerNet(1); st.load_state_dict(s['angle']); st=st.to(dev).eval(); g=nets()
for f in [x for i,x in enumerate(sorted(glob.glob(r'..\gui\logs\diag_142144\*.jpg'))[2999:3400]) if (i+1)%40==0]:
    with torch.no_grad(): print(f[-13:],'%.3f'%float(st(torch.sigmoid(g(L.to_input(cv2.imread(f),dev))))))
