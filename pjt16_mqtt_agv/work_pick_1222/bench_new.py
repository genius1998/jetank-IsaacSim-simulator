import sys,time,cv2; sys.path.insert(0,'/tmp/newpick')
import pick_vision as V, drive_pick as D
im=cv2.imread('/tmp/newpick/a.jpg')
def T(n,f,k=5):
    f(); t=time.time(); [f() for _ in range(k)]; print(n,'%.0fms'%((time.time()-t)/k*1000))
T('find both',lambda:[V.find(im,.03,0,V.COLORS,k,near=0.) for k in('bin','cube')])
o=[z for z in V.find(im,.03,0,V.COLORS,near=.3) if z['ok']]; print(len(o),o and V.cube_turn(im,o[0]))
if o: T('turn',lambda:V.cube_turn(im,o[0]))
T('plan',lambda:D.plan(.09,.18,30.,14.6,[(.2,-.2,.07)])); print(D.plan(.09,.18,30.,14.6))
