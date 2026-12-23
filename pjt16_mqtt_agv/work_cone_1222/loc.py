"""numpy 위치 추정기 (JETANK 에서도 그대로 쓸 코드)"""
import numpy as np, cv2, math
def rays(cam,u,v):
    fx,fy,cx,cy,p,r,h,k=cam
    a=(u-cx)/fx; b=(v-cy)/fy; q=np.sqrt(a*a+b*b+1e-9); th=q*(1+k*q*q)
    X=np.sin(th)*a/q; Y=np.sin(th)*b/q; Z=np.cos(th)
    X,Y=X*math.cos(r)-Y*math.sin(r),X*math.sin(r)+Y*math.cos(r)
    d=Y*math.cos(p)+Z*math.sin(p); f=Z*math.cos(p)-Y*math.sin(p); ok=d>.08; d=np.maximum(d,.08)
    return h*f/d,h*X/d,ok
class Localizer:
    RES=250            # px per mat side
    def __init__(self,tex_bgr,cam,loop):
        R=self.RES; self.pad=R//2; n=R+2*self.pad
        t=np.full((n,n,3),(112,112,114),np.uint8); t[self.pad:self.pad+R,self.pad:self.pad+R]=cv2.resize(tex_bgr,(R,R),interpolation=cv2.INTER_AREA)
        def feat(t):
            t=t.astype(np.float32)/255; l=t.mean(2,keepdims=True); return np.concatenate([(t-l)*2,l],2)
        self.maps=[]
        for s in (3.0,1.2):
            m=feat(cv2.GaussianBlur(t,(0,0),s)); gx=cv2.Sobel(m,cv2.CV_32F,1,0,ksize=3)/8*R; gy=cv2.Sobel(m,cv2.CV_32F,0,1,ksize=3)/8*R
            self.maps.append((m,gx,gy))
        v,u=np.mgrid[84:212:7,4:222:7]; u=u.ravel(); v=v.ravel(); f,r,ok=rays(cam,u.astype(float),v.astype(float)); ok&=f<.75
        self.u,self.v,self.f,self.r=u[ok],v[ok],f[ok].astype(np.float32),r[ok].astype(np.float32); self.loop=loop; self.n=n
        d=np.gradient(loop,axis=0); th=np.arctan2(d[:,1],d[:,0]); c=[]
        for i in range(0,len(loop),max(1,len(loop)//80)):
            for o in (-.14,-.08,-.03,.03,.08):
                for dt in np.linspace(-.75,.75,9): c.append((loop[i,0]-o*math.sin(th[i]),loop[i,1]+o*math.cos(th[i]),th[i]+dt))
        self.cand=np.array(c,np.float32)
    def obs(self,img):
        b=cv2.blur(img,(5,5)); o=b[self.v,self.u].astype(np.float32)/255
        w=np.percentile(o,85,axis=0); o=np.minimum(o/np.maximum(w,.15)*.96,1.2); l=o.mean(1,keepdims=True)
        return np.concatenate([(o-l)*2,l],1)
    def _px(self,p):
        c,s=np.cos(p[...,2:3]),np.sin(p[...,2:3]); x=p[...,0:1]+self.f*c-self.r*s; y=p[...,1:2]+self.f*s+self.r*c
        return x,y,np.clip((x*self.RES+self.pad).astype(np.int32),0,self.n-1),np.clip((y*self.RES+self.pad).astype(np.int32),0,self.n-1)
    def globalize(self,o):
        m=self.maps[0][0]; best=[]
        sub=slice(None,None,2); 
        for k in range(0,len(self.cand),400):
            p=self.cand[k:k+400]; _,_,ix,iy=self._px(p); e=((m[iy[:,sub],ix[:,sub]]-o[None,sub])**2).sum(2); best.append(np.minimum(e,.3).mean(1))
        e=np.concatenate(best); r=[]
        for j in np.argsort(e)[:6]: r.append(self.refine(self.cand[j],o,12))
        return min(r,key=lambda z:z[1])
    def refine(self,p,o,it=6):
        p=np.array(p,np.float64)
        for lv,(m,gx,gy) in enumerate(self.maps):
            for _ in range(it):
                x,y,ix,iy=self._px(p); d=m[iy,ix]-o; e=(d*d).sum(1); w=1/(1+e/.03)**2
                GX,GY=gx[iy,ix],gy[iy,ix]; dth=GX*(-(y-p[1]))[:,None]+GY*(x-p[0])[:,None]
                J=np.stack([GX,GY,dth],2).reshape(-1,3); W=np.repeat(w,4); A=(J*W[:,None]).T@J+np.diag([.5,.5,.05]); g=(J*W[:,None]).T@d.ravel()
                st=np.linalg.solve(A,g); st=np.clip(st,-.04,.04); p-=st
                if np.abs(st).max()<2e-4: break
        x,y,ix,iy=self._px(p); e=((self.maps[1][0][iy,ix]-o)**2).sum(1)
        return p,float((e/(e+.05)).mean())
