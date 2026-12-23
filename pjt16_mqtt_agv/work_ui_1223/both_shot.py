S=open('work_ui_1223/shot.py',encoding='utf8').read().split('\n'); i=[k for k,l in enumerate(S) if l.startswith('def shot')][0]; exec('\n'.join(S[:i+1]))
rx(); w.show_mode(True); w.ck_cone.setChecked(True); w.ck_pick.setChecked(True); shot('s_both'); w.start_auto(); print(json.loads(sent[-1])['arg_string'],w.btn_go.isEnabled(),w.lb_range.text()); w.sp_auto.setValue(.25); print(w.lb_range.text())
rx(agv_ver=3); print(w.btn_go.isEnabled(),w.lb_plan.text()); sys.stdout.flush(); os._exit(0)
