import sys,glob,cv2,numpy as np; sys.path[:0]=['agv']; import pick_vision as V
g=np.array([1.12,.95,.80]); n=b=0
for f in sorted(glob.glob('work_pick_1222/tour_093321/*.jpg'))+sorted(glob.glob('gui/logs/d*_1*/*.jpg'))[::3]:
    im=cv2.imread(f)
    if V.mat_share(im)>=.13: continue
    n+=1; b+=V.mat_share(np.clip(im*g,0,255).astype(np.uint8))>=.13
print('진짜 벗어난 화면을 푸르게 바꿔도 벗어난 것으로 봄',n-b,'/',n)
