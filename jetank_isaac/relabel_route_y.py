"""labels.csv 의 y 를 0.3 이하로 제한하고, 같은 조향이 나오도록 x 를 다시 계산 (원본은 labels_orig.csv 로 보관)."""
import csv, math, os, shutil, sys
for d in sys.argv[1:]:
    p = os.path.join(d, 'labels.csv')
    o = os.path.join(d, 'labels_orig.csv')
    if not os.path.exists(o):
        shutil.copy2(p, o)
    rows = list(csv.DictReader(open(o, encoding='utf-8')))
    n = 0
    for r in rows:
        for h in ('L', 'R'):
            x, y = float(r['x' + h]), float(r['y' + h])
            if y > 0.3:
                ang = math.atan(x / ((0.5 - y) / 2.0)) if abs(0.5 - y) > 1e-6 else 0.0
                r['x' + h] = f'{max(-1.0, min(1.0, 0.1 * math.tan(ang))):.4f}'
                r['y' + h] = '0.3000'
                n += 1
    with open(p, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rows)
    print(d, len(rows), 'rows,', n, 'labels clipped')
