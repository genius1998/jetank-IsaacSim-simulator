exec(open('work_ui_1223/shot.py',encoding='utf8').read().split("def shot(n)")[0]+"def shot(n)"+open('work_ui_1223/shot.py',encoding='utf8').read().split("def shot(n)")[1].split('\n')[0])
rx(); w.show_mode(True)
for v in (.05,.12,.18,.20,.25,.30,.35): w.sp_auto.setValue(v); print(v,round(w.sp_gain.value(),2),w.lb_range.text())
w.sp_gain.setValue(.15); print('조향 .15 ->',w.sp_auto.value()); w.ck_pick.setChecked(True); w.sp_auto.setValue(.30); shot('s_pick')
import time
def wait(): 
    t=time.time()
    while time.time()-t<.6: app.processEvents()
sent.clear(); wait(); print('멈춤 때 보낸 것',len(sent))
rx(manual_mode=0,pick_busy=1,ai_state='주행 중'); w.sp_auto.setValue(.22); wait(); print('집기 중',w.sp_auto.isEnabled(),json.loads(sent[-1])['arg_string'])
sys.stdout.flush(); os._exit(0)
