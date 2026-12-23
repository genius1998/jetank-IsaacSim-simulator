"""읽기만: '달리며 옮기기' 가 시작될 때까지 기다렸다가 끝날 때까지 화면과 상태를 저장한다"""
import sys,os,time,json
R=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0,R+'/common'); sys.path.append(R+'/venv/Lib/site-packages'); import protocol as P
D=R+'/work_pick_1222/tour_'+time.strftime('%H%M%S'); os.makedirs(D); L=open(D+'/state.jsonl','w',encoding='utf8'); s={'p':None,'busy':0,'t':time.time(),'end':0,'v':[]}
def msg(c,u,m):
    n=time.time()
    if m.topic==P.TOPIC_CAMERA: open(D+'/%.2f.jpg'%n,'wb').write(m.payload); return
    if m.topic==P.TOPIC_COMMAND: print(time.strftime('%H:%M:%S'),'명령',m.payload.decode()[:200],flush=True); return
    d=json.loads(m.payload.decode()); L.write(json.dumps(dict(d,t=n),ensure_ascii=False)+'\n'); L.flush(); s['t']=n; q=(d.get('pick_state'),d.get('msg'))
    if d.get('battery_v'): s['v'].append(d['battery_v'])
    if q!=s['p']: print(time.strftime('%H:%M:%S'),q,d.get('battery_v'),flush=True); s['p']=q
    if d.get('pick_busy'): s['busy']=1; s['end']=0
    elif s['busy'] and not s['end']: s['end']=n
c=P.new_client('tour-rec-%d'%os.getpid()); c.on_message=msg; c.on_connect=lambda c,*_:c.subscribe([(P.TOPIC_SENSING,0),(P.TOPIC_CAMERA,0),(P.TOPIC_COMMAND,0)]); c.connect(P.BROKER_HOST,P.BROKER_PORT,10); c.loop_start(); t=time.time(); gone=0
while time.time()-t<1500 and not (s['end'] and time.time()-s['end']>4):
    time.sleep(.3)
    if time.time()-s['t']>15 and not gone: print(time.strftime('%H:%M:%S'),'JETANK 상태가 15초째 안 옴',flush=True); gone=1; 
    if gone and s['busy']: break
    if gone and time.time()-s['t']<5: gone=0; print(time.strftime('%H:%M:%S'),'다시 연결',flush=True)
c.loop_stop(); print('전압',min(s['v'] or [0]),max(s['v'] or [0])); print(D)
