import json,time,os,sys,paho.mqtt.client as mq
L=r'C:\Users\SSAFY\Downloads\pjt16_mqtt_agv\gui\logs'; tag=time.strftime('%H%M%S'); D=L+'\\drive_'+tag; os.makedirs(D)
F=open(D+r'\log.jsonl','a',encoding='utf-8'); st=dict(n=0,last=0,img=0)
def on(c,u,m):
    try:
        now=time.time()
        if m.topic=='agv/camera':
            open(D+'\\%.2f.jpg'%now,'wb').write(m.payload); st['img']+=1; return
        s=m.payload.decode('utf-8','replace'); F.write(json.dumps({'r':now,'t':m.topic,'d':s},ensure_ascii=False)+'\n'); F.flush()
        if m.topic=='agv/sensing' and json.loads(s).get('ai_state')=='주행 중': st['n']+=1; st['last']=now
    except Exception as e: print('ERR',repr(e),flush=True)
c=mq.Client(mq.CallbackAPIVersion.VERSION2); c.on_message=on
c.on_connect=lambda c,*a: c.subscribe('agv/#'); c.connect('172.20.10.7'); c.loop_start()
e=time.time()+float(sys.argv[1])
while time.time()<e and not (st['n']>=10 and time.time()-st['last']>25): time.sleep(.5)
print(D,st)
