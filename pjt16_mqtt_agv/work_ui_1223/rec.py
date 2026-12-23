"""읽기만: 카메라 화면과 상태를 저장한다. rec.py 폴더 초"""
import sys,os,time,json
R=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0,R+'/common'); sys.path.append(R+'/venv/Lib/site-packages'); import protocol as P
D=R+'/work_ui_1223/'+sys.argv[1]; os.makedirs(D,exist_ok=True); L=open(D+'/state.jsonl','a',encoding='utf8')
def msg(c,u,m):
    n=time.time()
    if m.topic==P.TOPIC_CAMERA: open(D+'/%.2f.jpg'%n,'wb').write(m.payload); return
    L.write(json.dumps(dict(json.loads(m.payload.decode()),t=n,topic=m.topic),ensure_ascii=False)+'\n'); L.flush()
c=P.new_client('ui-rec-%d'%os.getpid()); c.on_message=msg; c.on_connect=lambda c,*_:c.subscribe([(P.TOPIC_SENSING,0),(P.TOPIC_CAMERA,0),(P.TOPIC_COMMAND,0),(P.TOPIC_EVENT,0)]); c.connect(P.BROKER_HOST,P.BROKER_PORT,10); c.loop_start(); time.sleep(float(sys.argv[2])); c.loop_stop()
