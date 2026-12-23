from diag_sim import *
for s in (1,4):
    rec=[]; print(run('photo diag x2',s,rec=rec)); q=[(min(float(A.body_gap(r[0],r[1],r[2],*c)) for c in S['photo diag x2']),)+tuple(round(v,2) for v in r[:3]) for r in rec]; print(min(q)); print([tuple(round(v,2) for v in r[:3]) for r in rec[90::25]])
