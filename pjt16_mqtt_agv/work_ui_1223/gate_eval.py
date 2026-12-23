# 수거함과 큐브가 놓인 집기 주행 녹화와 콘 주행 녹화에서, 갈림길 근처를 얼마나 알아보는지
import sys,cv2,os,torch,json,math,glob,bisect,pickle,numpy as np; from multiprocessing import Pool
R=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0]=[R+'/agv']; import diag_route as D
M=R+'/jetank_upload/models/'; d=None
def one(f):
    global d
    if d is None: torch.set_num_threads(1); cv2.setNumThreads(1); d=D.DiagDriver(M+'diag_map.npz',M+'cone_real.pth',torch.device('cpu'),False,log=lambda *a:None)
    im=cv2.imread(f); q,e=d._search(im); g,eg=d._search(im,d.all_cand,8); c=d.all_cand
    far=(np.hypot(c[:,0]-q[0],c[:,1]-q[1])>.2)|(abs((c[:,2]-q[2]+np.pi)%(2*np.pi)-np.pi)>.8); o,eo=d._search(im,c[far],8)
    return f,tuple(q),e,tuple(g),eg,tuple(o),eo,d.loc.on_mat(q)
if __name__=='__main__':
    F=[]
    for T in ('tour_110108','tour_100910','tour_102902','tour_095945'):
        S=[json.loads(l) for l in open(R+'/work_pick_1222/%s/state.jsonl'%T,encoding='utf8')]; t=[s['t'] for s in S]
        for f in glob.glob(R+'/work_pick_1222/%s/*.jpg'%T):
            s=S[min(len(S)-1,bisect.bisect(t,float(os.path.basename(f)[:-4])))]
            if s.get('ai_state','').startswith('주행'): F.append(f)
    F+=sorted(glob.glob(R+'/gui/logs/diag_142144/*.jpg'))[::8]+sorted(glob.glob(R+'/gui/logs/drive_113645/*.jpg'))[::4]+sorted(glob.glob(R+'/gui/logs/sim_093828/*.jpg'))[:900:2]
    F=sorted(F); print(len(F))
    with Pool(12) as p: r=p.map(one,F,chunksize=20)
    pickle.dump(r,open(R+'/work_ui_1223/gate.pkl','wb'))
