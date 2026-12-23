import sys,json,glob,os,cv2; sys.path[:0]=['agv']; import pick_vision as V, numpy as np
L=[json.loads(x) for x in open('work_ui_1223/live2/state.jsonl',encoding='utf8')]
for d in L:
    if 'text' in d and d['time'][11:]>'14:09': print(d['time'][11:19],d['text'])
    if d.get('cmd_string')=='mode_auto' and d['time'][11:]>'14:09': print(d['time'][11:19],'CMD',d['arg_string'][:70])
fs=sorted(glob.glob('work_ui_1223/live2/*.jpg')); print(os.path.basename(fs[-1]))
