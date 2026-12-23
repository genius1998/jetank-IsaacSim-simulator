import ast,collections
s=open(r'..\jetank_upload\agv_client_jetank.py',encoding='utf-8').read(); t=ast.parse(s); c=collections.Counter()
for n in t.body:
    if isinstance(n,(ast.FunctionDef,ast.ClassDef)): c[n.name]+=1
    if isinstance(n,ast.Assign):
        for a in n.targets:
            for e in (a.elts if isinstance(a,ast.Tuple) else [a]):
                if isinstance(e,ast.Name): c[e.id]+=1
print('dup',[k for k,v in c.items() if v>1]); print([l for l in s.splitlines() if 'cone_avoid import' in l or 'diag_route import' in l], 'DiagDriver(' in s)
