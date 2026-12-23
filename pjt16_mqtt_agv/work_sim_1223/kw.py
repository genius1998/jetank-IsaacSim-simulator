import json,numpy as np
o=json.load(open('track_sim_093828.json')); Q=[json.loads(l) for l in open(r'..\gui\logs\sim_093828\log.jsonl',encoding='utf-8')]; Q=[(r['r'],json.loads(r['d'])['ai_steer']) for r in Q if r['t']=='agv/sensing']; qt,qs=np.array(Q).T
t=np.array([v[0] for v in o]); th=np.unwrap([v[3] for v in o]); e=np.array([v[4] for v in o]); on=np.array([v[6]=='주행 중/본선' for v in o])
for nm,a,b in (('0.18','09:39:10','09:39:54'),('0.30','09:39:56','09:59')):
    S=[];W=[]
    for i in range(len(o)-15):
        j=i+15
        if a<=o[i][7] and o[j][7]<=b and t[j]-t[i]<8 and max(e[i],e[j])<.38 and on[i:j+1].all(): S.append(np.interp(np.linspace(t[i]-.4,t[j]-.4,25),qt,qs).mean()); W.append((th[j]-th[i])/(t[j]-t[i]))
    S,W=np.array(S),np.array(W); T=np.median(np.diff(t))*15; print(nm,'n',len(S),'구간 %.1f초'%T,'조향 평균 %.3f 회전 평균 %.3f'%(S.mean(),W.mean()))
    for k,z in ((1.5,-.056),(1.9,-.04),(1.7,-.04),(1.5,-.03),(1.3,-.03),(1.1,-.024)): d=k*(S-z)-W; print('   K_W %.1f ZERO %.3f: 평균 오차 %+.3f rad/s, 흩어짐 %.3f'%(k,z,d.mean(),d.std()))
    c=np.polyfit(S,W,1); print('   맞춤 K_W %.2f ZERO %.3f 상관 %.2f'%(c[0],-c[1]/c[0],np.corrcoef(S,W)[0,1]))
