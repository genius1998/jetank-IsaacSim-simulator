import json,time,sys,paho.mqtt.client as m
L=[]
try: c=m.Client(m.CallbackAPIVersion.VERSION2)
except AttributeError: c=m.Client()
c.on_message=lambda a,b,g:L.append((g.topic,g.payload.decode('utf-8','replace') if len(g.payload)<4000 else len(g.payload)))
c.connect('172.20.10.7',1883); c.subscribe('agv/#'); c.loop_start(); time.sleep(float(sys.argv[1]) if len(sys.argv)>1 else 4); c.loop_stop()
import collections; n=collections.Counter(t for t,_ in L); print(dict(n)); d=dict(L)
for t,v in d.items():
    if t=='agv/sensing': j=json.loads(v); print({k:x for k,x in j.items() if k.startswith(('ai_','pick','batt','mode','volt','time'))})
    elif not isinstance(v,int): print(t,v[:300])
