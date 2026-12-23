import io,re
src=io.open('../patch.py',encoding='utf8').read(); src2=io.open('../patch2.py',encoding='utf8').read().split('\n',1)[1]
F={}
def ed(fn,reps):
    s=F.get(fn) or io.open('agv/'+fn,encoding='utf8').read().replace('\r\n','\n'); 
    for i,(a,b) in enumerate(reps):
        if s.count(a)!=1: print('안 맞음',fn,s.count(a),repr(a[:110]))
        else: s=s.replace(a,b)
    F[fn]=s
body=src[src.index("ed('auto_drive.py'"):src.index("s=io.open('agv/diag_route.py'")]
exec(body); exec(src2)
