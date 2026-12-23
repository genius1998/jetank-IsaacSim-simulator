"""집기 명령을 GUI 처럼 보내고 끝날 때까지 상태를 본다. 예: send_cmd.py pick_place "aim=1;size=3.0;dx=0.0;dz=0.0" """
import sys,os,time,json
R=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0,R+'/common'); sys.path.append(R+'/venv/Lib/site-packages'); import protocol as P
cmd=sys.argv[1]; arg=sys.argv[2] if len(sys.argv)>2 else ''; st={'s':None,'busy':0,'seen':0,'cam':0}; D=R+'/work_pick_1222/run_'+time.strftime('%H%M%S'); os.makedirs(D)
def msg(c,u,m):
    if m.topic==P.TOPIC_CAMERA: open(D+'/%.2f.jpg'%time.time(),'wb').write(m.payload); return
    d=json.loads(m.payload.decode()); s=(d.get('pick_state'),d.get('msg'),d.get('is_finish'))
    if s!=st['s']: print(time.strftime('%H:%M:%S'),s,flush=True); st['s']=s
    if d.get("battery_v"): st.setdefault("v",[]).append(d["battery_v"])
    st['busy']=d.get('pick_busy'); st['seen']|=bool(st['busy'])
c=P.new_client('pick-send-%d'%os.getpid()); c.on_message=msg; c.on_connect=lambda c,*_:c.subscribe([(P.TOPIC_SENSING,0),(P.TOPIC_CAMERA,0)]); c.connect(P.BROKER_HOST,P.BROKER_PORT,10); c.loop_start(); time.sleep(1.5)
c.publish(P.TOPIC_COMMAND,P.make_command(cmd,arg),qos=1); t=time.time()
while time.time()-t<120 and not (time.time()-t>4 and not st['busy']): time.sleep(.2)
time.sleep(1.5); c.loop_stop(); print("전압",min(st.get("v",[0])),max(st.get("v",[0]))); print(D)
