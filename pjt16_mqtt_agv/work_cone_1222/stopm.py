import sys,time,json; sys.path.insert(0,r'..\common'); import protocol as P
L=[]; c=P.new_client('stop-m'); c.on_message=lambda c,u,m: L.append(json.loads(m.payload.decode())); c.connect('172.20.10.7',1883); c.subscribe(P.TOPIC_SENSING); c.loop_start(); time.sleep(.5)
c.publish(P.TOPIC_COMMAND,P.make_command('mode_manual'),qos=1); time.sleep(3); print('manual',L[-1]['manual_mode'],L[-1]['ai_state']); sys.exit(0 if L[-1]['manual_mode'] else 1)
