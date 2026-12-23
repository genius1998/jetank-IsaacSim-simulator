import sys,json; sys.path[:0]=['gui','common','.']; import remote_gui as G
from PySide6 import QtWidgets,QtGui
app=QtWidgets.QApplication([]); app.setFont(QtGui.QFont("Malgun Gothic",10)); w=G.RemoteController("127.0.0.1",1,"-",5); w.save_records=lambda *a,**k:None; w.show()
import inspect; f=[n for n,m in inspect.getmembers(G.RemoteController,inspect.isfunction) if 'self.lb_hold.setStyleSheet' in inspect.getsource(m)][0]; print(f)
for i,p in enumerate(["팔 초기화 완료","[빈 집게] 직선 입구에서 멈춰 좌우로 큐브 찾는 중","[큐브 들고 있음] 초록 수거함 발견 (앞 33cm, 옆 17cm), 옆까지 가는 중"]):
    d=json.load(open("work_pick_1222/sense.json",encoding="utf8")); d["pick_state"]=p; w.on_sensing(json.dumps(d)); app.processEvents(); m=w.grab(); m.copy(0,m.height()-110,m.width(),110).save("work_pick_1222/hold%d.png"%i); print(m.size(),w.lb_hold.text(),'|',w.lb_pick.text())
