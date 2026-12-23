exec(open(__file__.replace('shots.py','shot.py'),encoding='utf8').read())
import glob
F=sorted(glob.glob('work_pick_1222/tour_110108/*.jpg')); rx(); cam(F[60]); shot('1_manual')
w.btn_auto.click(); shot('2_auto')
w.ck_cone.setChecked(True); shot('3_cone')
w.ck_pick.setChecked(True); shot('4_both'); assert not w.btn_go.isEnabled()
w.ck_cone.setChecked(False); w.rb_order.setChecked(True); assert not w.btn_go.isEnabled()
[w.bt_color[k].click() for k in ('blue','red')]; shot('5_pick'); w.btn_go.click(); print(json.loads(sent[-1])['arg_string'])
rx(manual_mode=0,pick_busy=1,ai_state='주행 중',ai_route='본선',pick_state='[큐브 들고 있음] (담음: 파랑) 선 따라 달리며 빨강 수거함 찾는 중')
for t in ('옮길 순서: 파랑 → 빨강','빈 집게라서 큐브부터 찾음','선 따라 달리며 파랑 큐브 찾는 중','파랑 큐브 발견 (앞 21cm, 옆 14cm), 옆까지 가는 중','파랑 큐브를 집었음','파랑 큐브를 수거함에 넣었음 (지금까지 담은 색: 파랑)','트래픽콘 인식 (카메라 앞 약 32cm)','갈림길에서 멈춰 정상 경로에 트래픽콘이 있는지 확인 중','정상 경로에 트래픽콘이 있어서 사선 길로 우회하기로 결정','사선 길을 지나 원래 경로로 돌아옴'): ev(t)
shot('6_running'); w.tabs.setCurrentIndex(1); shot('7_log'); w.tabs.setCurrentIndex(4); shot('8_adv')
rx(manual_mode=0); w.ck_pick.setChecked(False)
def v(): return round(w.sp_auto.value(),2),round(w.sp_gain.value(),2)
print('연동',v()); r=[]
for s in (.05,.12,.18,.24,.30,.35): w.sp_auto.setValue(s); r.append(v())
print(r); w.sp_auto.setValue(.18); w.sp_gain.setValue(.10); r=[]
for _ in range(12): w.sp_gain.stepUp(); r.append(v())
print('조향 올림',r); [w.sp_gain.stepDown() for _ in range(6)]; print('내림',v()); w.sp_auto.setValue(.30); w.ck_pick.setChecked(True); print('집기 켬',v()); w.ck_pick.setChecked(False); print('끔',v()); w.ck_link.setChecked(False); w.sp_auto.setValue(.2); print('연동 끔',v())
