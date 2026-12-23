import sys,time,json; sys.path.insert(0,r'..\common'); import protocol as P
s=[None]; c=P.new_client('wait-idle')
def m(c,u,q):
    d=json.loads(q.payload.decode()); s[0]=d['manual_mode']==1 if s[0] is not None or True else None; s.append((time.time(),bool(d['manual_mode'])))
c.on_message=m; c.on_connect=lambda c,*a: c.subscribe(P.TOPIC_SENSING); c.connect('172.20.10.7',1883); c.loop_start(); t0=time.time()
while time.time()-t0<1500:
    time.sleep(1); r=[x for x in s[1:] if time.time()-x[0]<8]
    if len(r)>=6 and all(x[1] for x in r): print('IDLE',time.strftime('%H:%M:%S')); sys.exit(0)
print('still driving or offline'); sys.exit(1)
