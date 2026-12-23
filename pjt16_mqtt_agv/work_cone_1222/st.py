import sys,time,json; sys.path.insert(0,r'..\common'); import protocol as P
c=P.new_client('chk-ro'); c.on_message=lambda c,u,m: print(m.topic, m.payload.decode()[:700] if m.topic!=P.TOPIC_CAMERA else len(m.payload))
c.connect('172.20.10.7',1883); c.subscribe([(P.TOPIC_SENSING,0),(P.TOPIC_STATUS,0),(P.TOPIC_CAMERA,0)]); c.loop_start(); time.sleep(2.5)

