import sys
from multiprocessing import Pool
def f(a):
    from simp import run,S
    k,s=a; return k,s,run(S[k],s,(.18,.30)[s%2])
if __name__=='__main__':
    from simp import S
    import numpy as np
    N=int(sys.argv[1]); J=[(k,s) for k in S for s in range(N)]; R={}
    with Pool(8) as p:
        for k,s,r in p.imap_unordered(f,J): R.setdefault(k,[]).append((s,*r))
    bad=0
    for k in S:
        q=sorted(R[k]); g=np.array([x[1] for x in q]); bad+=(g<0).sum(); print('%-22s gap cm min %5.1f mean %5.1f hit %d/%d lap %.2f back %s'%(k,g.min()*100,g.mean()*100,(g<0).sum(),N,min(x[2] for x in q),[x[4] for x in q]))
    print('hits',bad,'/',len(J))
