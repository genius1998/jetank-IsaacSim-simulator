import sys,json,os; R=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); os.chdir(R); sys.path[:0]=['gui','common']; import remote_gui as G
from PySide6 import QtWidgets,QtGui,QtCore
G.LOG_DIR=R+'/work_ui_1223/logs'
app=QtWidgets.QApplication([]); app.setStyle("Fusion"); app.setFont(QtGui.QFont("Malgun Gothic" if os.name=='nt' else "NanumGothic",10)); w=G.RemoteController("127.0.0.1",1,"-",5); w.save_records=lambda *a,**k:None; w.resize(1024,536); w.show()
sent=[]; w.mqtt.publish=lambda t,p: sent.append(p) or True
base=json.load(open(R+"/work_pick_1222/sense.json",encoding="utf8")); base.update(ai_state='준비 완료',ai_route='-',pick_state='',pick_busy=0,manual_mode=1,battery_v=12.1,agv_ver=3); base.pop('ai_cones',None)
def rx(**k): w.set_broker_state(True,'연결됨'); w.on_sensing(json.dumps(dict(base,**k)))
def ev(t): w.on_event(json.dumps({"time":"","text":t}).encode())
def cam(p): w.on_camera(open(p,'rb').read())
def shot(n): app.processEvents(); app.processEvents(); m=w.grab(); m.save(R+'/work_ui_1223/%s.png'%n); print(n,m.size().toTuple(),'min',w.minimumSizeHint().toTuple())
