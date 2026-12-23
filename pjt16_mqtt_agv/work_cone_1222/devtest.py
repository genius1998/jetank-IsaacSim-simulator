import sys,time,json,cv2; sys.path.insert(0,'/workspace/pjt16')
import agv_client_jetank as B
mot=[]; a=B.AutoDriver(lambda l,r:mot.append((round(l,3),round(r,3))),lambda:None,B.DEFAULT_MODELS,B.import_robot)
def tilt():
    from SCSCtrl import TTLServo
    TTLServo.servoAngleCtrl(5,-30,1,100); time.sleep(1)
a.set_tilt=tilt; a.start(); t=time.time()
while not (a.ready or a.error) and time.time()-t<100: time.sleep(.5)
print('ready',a.ready,a.error,'%.0fs'%(time.time()-t))
if a.ready:
    for cone in (False,True):
        a.enable(.18,cone=cone)
        for _ in range(5): time.sleep(1.5); print(json.dumps(a.status(),ensure_ascii=False),mot[-1:])
        if a.avoid is not None and cone:
            im=a.camera.value.copy(); cv2.imwrite('/workspace/pjt16/bench/live.jpg',im); a.disable(); time.sleep(.5)
            for n,f in (('cone',lambda:a.avoid._see(im)),('search',lambda:a.avoid._search(im))):
                T=[]
                for _ in range(6): s=time.time(); r=f(); T.append(int((time.time()-s)*1000))
                print(n,T,r)
    a.disable(); a.camera.stop()
a._run=False
import os; os._exit(0)
