import sys,time,json,os; sys.path.insert(0,r'..\common'); import protocol as P
D=r'..\gui\logs\diag_'+time.strftime('%H%M%S'); os.makedirs(D); L=open(D+r'\log.jsonl','a',encoding='utf-8'); print(D,flush=True)
def m(c,u,q):
    t=time.time()
    if q.topic==P.TOPIC_CAMERA: open(D+'\\%.2f.jpg'%t,'wb').write(q.payload)
    else: L.write(json.dumps(dict(r=t,t=q.topic,d=q.payload.decode('utf-8','replace')),ensure_ascii=False)+'\n'); L.flush()
def on(c,*a): c.subscribe([(P.TOPIC_SENSING,0),(P.TOPIC_CAMERA,0),(P.TOPIC_COMMAND,0),(P.TOPIC_STATUS,0)])
c=P.new_client('rec-diag'); c.on_message=m; c.on_connect=on; c.connect('172.20.10.7',1883); c.loop_start(); time.sleep(3600)

