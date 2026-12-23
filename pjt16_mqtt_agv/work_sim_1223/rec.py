# 실물 주행 기록 (받기만 함): gui/logs/sim_시각/ 에 화면 jpg 와 log.jsonl. 40분 뒤 스스로 끝남. 멈춰 있을 때는 화면을 저장하지 않음
import json,time,os,base64,paho.mqtt.client as M
D=time.strftime('gui/logs/sim_%H%M%S'); os.makedirs(D); f=open(D+'/log.jsonl','w',encoding='utf-8'); st={'on':0}
def on(c,u,g):
    r=time.time(); p=g.payload
    if g.topic=='agv/camera':
        if r-st['on']>3: return
        j=p.find(b'\xff\xd8')
        if j<0:
            q=json.loads(p); p=base64.b64decode(max((v for v in q.values() if isinstance(v,str)),key=len).split(',')[-1]); j=0
        open('%s/%.2f.jpg'%(D,r),'wb').write(p[j:])
    elif len(p)<8000:
        d=p.decode('utf-8','replace'); f.write(json.dumps({'r':r,'t':g.topic,'d':d},ensure_ascii=False)+'\n'); f.flush()
        if g.topic=='agv/sensing' and json.loads(d).get('ai_state') not in ('준비 완료','일시 정지'): st['on']=r
try: c=M.Client(M.CallbackAPIVersion.VERSION2)
except AttributeError: c=M.Client()
c.on_message=on; c.on_connect=lambda c,*a:c.subscribe('agv/#'); c.reconnect_delay_set(1,5); c.connect('172.20.10.7'); c.loop_start(); print(D,flush=True); time.sleep(2400)
