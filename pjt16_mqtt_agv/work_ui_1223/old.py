exec(open(__file__.replace('old.py','shot.py'),encoding='utf8').read())
w.btn_auto.click(); print(w.btn_go.isEnabled(),w.lb_plan.text()); rx(agv_ver=0); print(w.btn_go.isEnabled(),w.lb_plan.text()); rx(); print(w.btn_go.isEnabled(),w.lb_plan.text())
w.last_rx-=G.datetime.timedelta(seconds=9); w.check_agv_alive(); print(w.btn_go.isEnabled(),w.lb_plan.text())
