import sys,time,json; sys.path.insert(0,r'..\common'); import protocol as P
B=[];F=[]; c=P.new_client('wait-box')
def m(c,u,q):
    if q.topic==P.TOPIC_CAMERA:
        d=P.unpack_boxes(q.payload)
        if d: B.append((time.strftime('%H%M%S'),q.payload,d))
    else:
        d=json.loads(q.payload.decode())
        if not d['manual_mode']: F.append((d['time'][11:19],d.get('ai_fps'),d.get('ai_state'),d.get('ai_route')))
c.on_message=m; c.on_connect=lambda c,*a: c.subscribe([(P.TOPIC_SENSING,0),(P.TOPIC_CAMERA,0)]); c.connect('172.20.10.7',1883); c.loop_start(); t0=time.time(); t1=None
while time.time()-t0<3000:
    time.sleep(1)
    if t1 is None and any(d['box'] for _,_,d in B): t1=time.time()
    if t1 and time.time()-t1>60: break
import pickle; pickle.dump([(h,p) for h,p,d in B if d['box']],open('boxes.pkl','wb'))
f=[x[1] for x in F if x[1]]; print('frames',len(B),'with cone',sum(bool(d['box']) for _,_,d in B),'fps avg',round(sum(f)/max(len(f),1),1)); last=None
for x in F:
    if x[2:]!=last: print(x); last=x[2:]
