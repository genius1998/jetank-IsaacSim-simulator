import cv2,numpy as np,glob,os,sys,time
sys.path[:0]=['agv']; import pick_vision as V
def share(bgr):
    b=bgr[bgr.shape[0]//2:].astype(np.float32); g=b.mean(2); t=np.percentile(g,60); m=g>=t
    w=np.median(b[m],0); b2=np.clip(b*(w.mean()/np.maximum(w,1)),0,255).astype(np.uint8)
    return w,b2
for h,w0 in (('live2',None),):
    for f in sorted(glob.glob('work_ui_1223/%s/*.jpg'%h)):
        t=time.strftime('%H:%M:%S',time.localtime(float(os.path.basename(f)[:-4])))
        if t in ('14:14:02','14:14:10','14:15:42','14:16:04','14:16:12','13:49:45','13:52:00','13:55:00'):
            im=cv2.imread(f); hs=cv2.cvtColor(im[112:],cv2.COLOR_BGR2HSV); g=cv2.cvtColor(im[112:],cv2.COLOR_BGR2GRAY).astype(np.float32); sd=cv2.blur(g*g,(5,5))-cv2.blur(g,(5,5))**2
            br=hs[...,2]>130; print(t,'share %.3f'%V.mat_share(im),'밝음 %.2f'%br.mean(),'밝은 곳 S',np.percentile(hs[...,1][br],[5,25,50,75]),'평평 %.2f'%((sd<25)&br).mean(),'BGR',np.median(im[112:][br],0))
