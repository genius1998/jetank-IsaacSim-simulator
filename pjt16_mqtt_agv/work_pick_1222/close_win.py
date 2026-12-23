# GUI 창에 '닫기'를 보낸다 (닫을 때 센싱 데이터를 저장하도록)
import ctypes as C,sys
X=C.CDLL('libX11.so.6'); X.XOpenDisplay.restype=C.c_void_p; X.XDefaultRootWindow.restype=C.c_ulong; X.XInternAtom.restype=C.c_ulong
for f in ('XDefaultRootWindow','XFlush','XCloseDisplay'): getattr(X,f).argtypes=[C.c_void_p]
X.XInternAtom.argtypes=[C.c_void_p,C.c_char_p,C.c_int]
X.XGetWindowProperty.argtypes=[C.c_void_p,C.c_ulong,C.c_ulong,C.c_long,C.c_long,C.c_int,C.c_ulong]+[C.c_void_p]*5
class CM(C.Structure): _fields_=[('type',C.c_int),('serial',C.c_ulong),('send',C.c_int),('d',C.c_void_p),('win',C.c_ulong),('mt',C.c_ulong),('fmt',C.c_int),('l',C.c_long*5)]
class EV(C.Union): _fields_=[('cm',CM),('pad',C.c_long*24)]
X.XSendEvent.argtypes=[C.c_void_p,C.c_ulong,C.c_int,C.c_long,C.POINTER(EV)]
d=X.XOpenDisplay(b':0'); at=lambda s:X.XInternAtom(d,s,0)
def prop(w,a):
    t,n,b=C.c_ulong(),C.c_ulong(),C.c_ulong(); f=C.c_int(); p=C.POINTER(C.c_ulong)()
    X.XGetWindowProperty(d,w,at(a),0,1024,0,0,C.byref(t),C.byref(f),C.byref(n),C.byref(b),C.byref(p)); return [p[i] for i in range(n.value)] if f.value==32 else []
pid=int(sys.argv[1]); ws=[w for w in prop(X.XDefaultRootWindow(d),b'_NET_CLIENT_LIST') if prop(w,b'_NET_WM_PID')==[pid]]; print('windows',ws)
if len(sys.argv)>2:
    for w in ws:
        e=EV(); e.cm.type=33; e.cm.win=w; e.cm.mt=at(b'WM_PROTOCOLS'); e.cm.fmt=32; e.cm.l[0]=at(b'WM_DELETE_WINDOW'); X.XSendEvent(d,w,0,0,C.byref(e)); X.XFlush(d)
