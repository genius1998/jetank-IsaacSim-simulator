import sys,os,time,subprocess
R=r'C:\Users\SSAFY\Downloads\pjt16_mqtt_agv'; S=os.path.dirname(os.path.abspath(__file__))
b=subprocess.Popen([r'C:\Program Files\mosquitto\mosquitto.exe','-c',S+r'\t.conf']); time.sleep(1)
env=dict(os.environ,PYTHONPATH=S+r'\stub',PYTHONIOENCODING='utf-8')
a=subprocess.Popen([r'C:\Users\SSAFY\isaacsim_venv\Scripts\python.exe','-W','ignore','-u',R+r'\jetank_upload\agv_client_jetank.py','--broker','127.0.0.1','--port','18830'],env=env,stdout=open(S+r'\agv.log','w'),stderr=subprocess.STDOUT)
try:
    sys.path.insert(0,R+r'\gui'); import remote_gui as G
    G.LOG_DIR=S; app=G.QtWidgets.QApplication([]); app.setFont(G.QtGui.QFont('Malgun Gothic',10))
    w=G.RemoteController('127.0.0.1',18830,'-'); w.show()
    def spin(t):
        e=time.time()+t
        while time.time()<e: app.processEvents(); time.sleep(.01)
    spin(20); w.btn_auto.click(); spin(4); w.sp_gain.setValue(0.15); spin(2); w.grab().save(S+r'\gui.png'); print(w.lb_mode.text())
    w.btns['stop'].click(); spin(1.5); w.sp_gain.setValue(0.1); spin(1.5); w.btn_cam.click(); spin(4); print(w.lb_mode.text()); print(w.log_view.toPlainText()); w.close()
finally: a.terminate(); b.terminate()
