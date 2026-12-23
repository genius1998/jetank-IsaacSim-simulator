import sys; D=sys.argv[1]
def ed(f,*rs):
    p=D+'/'+f; b=open(p,'rb').read(); crlf=b'\r\n' in b; s=b.decode('utf8').replace('\r\n','\n')
    for a,n in rs: assert s.count(a)==1,(s.count(a),a[:80]); s=s.replace(a,n)
    open(p,'wb').write((s.replace('\n','\r\n') if crlf else s).encode('utf8'))
ed('drive_pick.py',
("def clear(x, y, ox, oy, pad):",'''def gap(ox, oy):
    """지금 차체와 (ox, oy) 사이 거리"""
    return math.hypot(max(-0.135 - ox, ox - 0.07, 0.0), max(abs(oy) - 0.0925, 0.0))


def clear(x, y, ox, oy, pad):'''),
('                        if (k, c) != ("cube", o[0]) and clear(0, 0, x, y, r):\n','                        if (k, c) != ("cube", o[0]):\n'),
('            p = plan(fx, fy, face, self.drive[1], others) or plan(fx, fy, face, self.drive[1], others, 10.0)\n','''            p = None
            for k in (1.0, 0.75):                          # 길이 없으면 둘레 물건과의 여유를 조금 줄여서 다시 찾는다
                near = [(x, y, t) for x, y, t in ((x, y, min(k * r, gap(x, y) - 0.003)) for x, y, r in others) if t > 0]      # 이미 가까운 것에는 더 가까워지지만 않게
                p = p or plan(fx, fy, face, self.drive[1], near) or plan(fx, fy, face, self.drive[1], near, 10.0)
'''),
('    def _near(self, kind, want, q):\n','''    def _fresh(self):
        """카메라가 앞으로 다 돌아온 뒤에 찍힌 화면을 기다린다. 도는 중에 찍힌 화면으로는 자리를 틀리게 안다"""
        self._sleep(0.2)
        last, got, t0 = self.get_image(), 0, time.time()
        while got < 2 and time.time() - t0 < 2.0:
            self._sleep(0.02)
            img = self.get_image()
            if img is not None and img is not last:
                last, got = img, got + 1

    def _near(self, kind, want, q):
'''),
('                            self._confirm(new[0])\n','                            self._confirm(new[0])\n                            self._fresh()\n'),
('                if odo > lap:\n','                if odo > lap + (0.6 if told else 0.0):     # 방금 찾은 것은 옆까지 가 본다\n'))
