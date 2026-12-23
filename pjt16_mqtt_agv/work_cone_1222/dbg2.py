from loop3d import *
import loop3d
def trace(name,seed,out):
    lg=[]; o=A.ConeDriver.step
    def st(self,img,now,speed):
        r=o(self,img,now,speed); key=(r[2],r[3],len(self.known()),self.pose is None or self.err>.36)
        if not lg or lg[-1][1]!=key: 
            p=self.pose; lg.append((round(now,1),key)); print('%6.1f'%now,r[2],r[3],'pose',None if p is None else np.round(p,2),'err %.2f'%self.err,'cones',[tuple(round(v,3) for v in k) for k in self.cones],'cur',None if self.pl.cur is None else np.round(self.pl.cur,2)); 
            if len(lg)<40: cv2.imwrite('fr_%s_%02d.jpg'%(out,len(lg)),img)
        return r
    A.ConeDriver.step=st; r=run(name,seed,(.18,.30)[seed%2]); A.ConeDriver.step=o; print(name,seed,r)
from simp import S
import sys
A.ConeDriver.__init__.__globals__
for n,s in (('green',1),('blue',0),('blue',1),('top side arc',1),('user photo1',1),('orange+green',1)):
    print('=====',n,s,np.round(S[n],3)); trace(n,s,n[:2]+str(s))
