import cv2,json,numpy as np,sys
t=cv2.resize(cv2.imread('tex_new.png'),(250,250),interpolation=cv2.INTER_AREA)
np.savez_compressed(r'..\jetank_upload\models\diag_map.npz',tex=t,cam=np.array(json.load(open(sys.argv[1]))),loop=np.load('loop_new.npy'))
