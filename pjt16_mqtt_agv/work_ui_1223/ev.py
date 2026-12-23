import json,sys
L=[json.loads(x) for x in open('work_ui_1223/%s/state.jsonl'%sys.argv[1],encoding='utf8')]; f={}; T=sys.argv[2]
for d in L:
    if d['time'][11:]<T: continue
    if 'text' in d: print(d['time'][11:19],d['text'][:110])
    elif d.get('cmd_string'): print(d['time'][11:19],'CMD',d['cmd_string'],d['arg_string'][:70])
    elif d.get('ai_fps') and d.get('ai_state')=='주행 중': f.setdefault((d['ai_cone'],d['pick_busy']),[]).append(d['ai_fps'])
print({k:(len(v),sorted(v)[len(v)//2],min(v)) for k,v in f.items()}); print(L[-1]['time'],L[-1].get('ai_state'),L[-1].get('battery_v'))
