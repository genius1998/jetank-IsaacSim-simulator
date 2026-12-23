import sys,pickle,os; os.environ.setdefault('QT_QPA_PLATFORM','offscreen'); sys.path.insert(0,r'..\gui'); import remote_gui as G
from PySide6 import QtGui,QtWidgets,QtCore
app=QtWidgets.QApplication([]); QtGui.QFontDatabase.addApplicationFont(r'C:\Windows\Fonts\malgun.ttf'); app.setFont(QtGui.QFont('Malgun Gothic',9))
L=pickle.load(open('boxes.pkl','rb')); k=[L[i*(len(L)-1)//11] for i in range(12)]
class S(QtWidgets.QLabel):
    draw_boxes=G.__dict__[[c for c in dir(G) if hasattr(getattr(G,c),'draw_boxes')][0]].draw_boxes
s=S(); sh=QtGui.QPixmap(4*420,3*420); g=QtGui.QPainter(sh)
for i,(h,d) in enumerate(k):
    pm=QtGui.QPixmap(); assert pm.loadFromData(d); w=pm.width(); pm=pm.scaled(420,420,QtCore.Qt.KeepAspectRatio,QtCore.Qt.SmoothTransformation)
    s.draw_boxes(pm,G.P.unpack_boxes(d),pm.width()/w); g.drawPixmap(i%4*420,i//4*420,pm)
g.end(); sh.save(sys.argv[1]); print([h for h,_ in k])
