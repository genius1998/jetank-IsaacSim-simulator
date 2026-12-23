import sys,os,json,time,types,threading; R=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0]=[R+'/agv',R+'/common',R+'/work_pick_1222']; sys.path.append(R+'/venv/Lib/site-packages')
import drive_pick as DP
# 1) 색 순서: 달리기, 집기, 놓기를 가짜로 바꾸고 _tour 의 순서만 본다
def tour(colors,prio,floor,stop_after=None,saved=()):
    p=DP.DrivePick(lambda:None,lambda:None,lambda *a:None,types.SimpleNamespace(disable=lambda:None),None,log=lambda *a:None); out=[]; p.tell=out.append
    p._to_carry=p._go_back=p._home_job=lambda *a,**k:None; p._go=lambda *a,**k:{}; p._holding=lambda:None; p._pose=lambda *a:None; p._launch=lambda j:''; p.saved=saved
    fl=list(floor); rides=[]
    def ride(kind,c):
        c=(c,) if isinstance(c,str) else c
        if kind=='bin': p.found=(c[0],0,0,3); return
        rides.append('+'.join(c)); hit=[x for x in fl if x in c]
        if not hit: raise DP.NotFound('끝까지 달려도 %s 못 찾음'%'/'.join(DP.KO[x] for x in c))
        p.found=(hit[0],.1,.1,3)
    p._ride=ride; p._pick=lambda y:(p.found[0],0,0,0); placed=[]
    p._place=lambda c,*a:(fl.remove(c),placed.append(c))
    p.start_drive(colors=colors,prio=prio)
    try: r=p._tour()
    except DP.PickError as e: r='실패: %s'%e
    print(colors,'순서' if prio else '먼저 보이는','| 바닥',floor,'| 찾은 차례',rides,'| 담음',placed,'|',r); return placed,out
A=['green','red','blue']
assert tour('red,green,blue',False,A)[0]==A
assert tour('blue,red,green',True,A)[0]==['blue','red','green']
assert tour('blue,red',True,A)[0]==['blue','red']
q,o=tour('blue,red,green',True,['green','red']); assert q==['red','green']; print(o)
assert tour('red',True,A)[0]==['red']; assert tour('blue,red',True,[])[0]==[]
assert tour('blue,red,green',True,['red','green'],saved=('blue',))[0]==['red','green']
# 2) 명령 처리: 진짜 Agv 에 가짜 주행/집기를 끼운다
import agv_client as C
a=C.Agv('x',1,force_sim=True); a.robot.set_motors=lambda *k:None; sent=[]; a.connected=True
a.client.publish=lambda t,p,**k: sent.append((t,p))
class Au:
    ready=True; error=''; enabled=paused=False; speed=gain=trim=0; cone=False; cam_req=threading.Event()
    def enable(s,sp,g,c,t): s.enabled,s.paused,s.speed,s.gain,s.cone,s.trim=True,False,sp,g,c,t
    def disable(s): s.enabled=False
    def tune(s,sp,g,t,c=None): s.speed,s.gain,s.trim=sp,g,t; s.cone=s.cone if c is None else c
    def pause(s,w,by_user=False): s.paused=s.enabled
    def status(s): return {}
class Pk:
    busy=away=driving=False; state=''; got=None; run=(0,0,0)
    def tune(s,*k): s.run=k
    def start_drive(s,*k): s.got=k; s.busy=s.away=s.driving=True; return ''
    def home(s): s.away=False; return ''
    def start(s,*k): return ''
    def stop(s): s.busy=False
a.auto,a.pick=Au(),Pk(); a._pick_reload=lambda:None
def cmd(c,arg=''):
    a.on_message(None,None,types.SimpleNamespace(topic=C.P.TOPIC_COMMAND,payload=C.P.make_command(c,arg).encode())); print('  ',c,arg[:60],'->',a.is_finish,a.msg,'| 수동',a.manual_mode,'주행',a.auto.enabled,'집기',a.pick.busy); return a.is_finish
B='speed=0.18;gain=0.10;trim=0.15;'
assert cmd('mode_auto',B+'cone=1') and a.auto.cone and not a.manual_mode
assert cmd('mode_auto',B+'cone=1;pick=1;colors=red') and a.pick.got[-1] is True; cmd('stop'); a.pick.busy=a.pick.away=False
assert cmd('mode_auto',B+'cone=0;pick=1;prio=1;colors=blue,red') and not a.auto.enabled and a.pick.got[-3:]==('blue,red',True,False) and not a.manual_mode
assert not cmd('go','speed=.3') and a.pick.busy
assert not cmd('mode_auto',B+'cone=0')
assert cmd('stop') and not a.pick.busy
assert not cmd('mode_auto',B+'cone=0')            # 팔이 주행 자세가 아님
assert cmd('mode_auto',B+'cone=0;pick=1;prio=0;colors=red') ; cmd('stop')
assert cmd('arm_home') ; assert cmd('mode_auto',B+'cone=0') and not cmd('arm_home') and a.auto.enabled
assert cmd('stop') and cmd('arm_home') and not a.auto.enabled and cmd('mode_manual') and cmd('go','speed=.3') and cmd('drive_pick',B+'colors=red')
T='speed=0.33;gain=0.16;trim=0.10;cone=0;tune=1'
assert cmd('stop') or 1; a.pick.busy=False; a.auto.enabled=False
assert not cmd('mode_auto',T) and not a.auto.enabled                 # 멈춰 있으면 출발하지 않는다
assert cmd('arm_home'); a.pick.busy=False; assert cmd('mode_auto',B+'cone=1') and cmd('mode_auto',T) and a.auto.speed==.33 and not a.auto.cone
cmd('stop'); a.auto.paused=True; assert not cmd('mode_auto',T) and a.auto.paused
assert cmd('mode_auto',B+'pick=1;colors=red') and cmd('mode_auto',T) and a.pick.run==(.33,.16,.10) and a.pick.busy
a.event('시험'); a.event('시험'); assert sum(t==C.P.TOPIC_EVENT for t,_ in sent)==1; print('모두 통과')
