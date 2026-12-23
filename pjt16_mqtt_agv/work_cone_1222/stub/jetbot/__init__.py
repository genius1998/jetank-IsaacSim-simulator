import glob,threading,time,cv2
class Robot:
    def set_motors(s,l,r): s.k=getattr(s,'k',0)+1; (s.k%10==1) and print('MOTOR %.2f %.2f'%(l,r))
    def stop(s): print('STOP')
class Camera:
    _i=None
    @classmethod
    def instance(c,**k): c._i=c._i or c(); return c._i
    @classmethod
    def clear_instance(c): c._i=None
    def __init__(s):
        s.fs=sorted(glob.glob(r'C:\Users\SSAFY\Downloads\road_following_backup\Road_Following\dataset_xy_test\*.jpg')); s.value=cv2.imread(s.fs[0]); s.on=True
        threading.Thread(target=s.r,daemon=True).start()
    def r(s):
        i=0
        while s.on: s.value=cv2.imread(s.fs[i%len(s.fs)]); i+=1; time.sleep(.1)
    def stop(s): s.on=False
