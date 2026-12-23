"""실제 Agv.on_message 로 명령 처리 확인 (가상 서보, 통신 없음)"""
import sys,os,time,json,types
R=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0]=[R+'/jetank_upload',R+'/agv',R+'/work_pick_1222']; sys.path.append(R+'/venv/Lib/site-packages')
import agv_client_jetank as M,sim_drive as S
a=M.Agv('x',1883,force_sim=True); w=S.W((.6,.15),'red',(1.2,-.17))
class Au:
    ready=True; error=''; camera=type('C',(),{'value':property(lambda s:w.image())})(); cam_req=__import__('threading').Event(); speed=gain=trim=0; cone=False
    def __getattr__(s,n): return lambda *x,**k: {} if n=='status' else ''
a.auto=S.Auto(w); a.auto.ready=True; a.auto.camera=Au.camera; a.auto.cam_req=Au.cam_req; a.auto.status=lambda:{}; a.auto.resume=lambda:None; a.auto.speed=a.auto.gain=a.auto.trim=0; a.auto.cone=False
a.auto.pause=lambda *x,**k: (setattr(a.auto,"paused",True),w.wheels(0,0)); a.pick=M.DrivePick(a._pick_image,lambda:w.wheels(0,0),a._pick_done,a.auto,w.wheels,bus=w); a.pick.size=.03
def send(c,arg=''): a.on_message(None,None,types.SimpleNamespace(topic=M.P.TOPIC_COMMAND,payload=M.P.make_command(c,arg).encode())); print('->',c,arg,'|',a.is_finish,a.msg,'| busy',a.pick.busy,'away',a.pick.away)
def st(m): print(m,'| 바퀴',w.v,'busy',a.pick.busy,'state',a.pick.state)
send('drive_pick','speed=0.25;gain=0.1;trim=0.15;size=3.0'); time.sleep(9); st('달리는 중'); send('go'); send('mode_auto'); send('stop'); time.sleep(.3); st('정지 뒤'); time.sleep(1); print(a.msg)
send('mode_auto'); send('arm_home')
while a.pick.busy: time.sleep(.1)
print(a.msg,'away',a.pick.away); send('drive_pick','speed=0.25'); time.sleep(8); st('다시 달림'); a.on_disconnect(None,None); time.sleep(.5); st('통신 끊김'); a.auto.paused=False; time.sleep(1); st('통신 돌아온 뒤')
send('arm_home')
while a.pick.busy: time.sleep(.1)
send('drive_pick','speed=0.25'); time.sleep(8); send('mode_manual'); time.sleep(.5); st('수동 모드')
