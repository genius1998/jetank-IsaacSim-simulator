"""track_log CSV -> cross-track error stats. usage: python cte_stats.py a.csv [b.csv ...]"""
import csv, math, sys
for f in sys.argv[1:]:
    rows = [r for r in csv.DictReader(open(f)) if float(r['t']) >= 5.0]
    if not rows:
        print(f, 'no rows'); continue
    c = sorted(abs(float(r['cte'])) * 100 for r in rows)
    n = len(c)
    xs = [(float(r['x']), float(r['y'])) for r in rows]
    dist = sum(math.dist(xs[i], xs[i + 1]) for i in range(n - 1))
    first_off = next((float(r['t']) for r in rows if abs(float(r['cte'])) > 0.05), None)
    print(f'{f.split(chr(92))[-1]}: {float(rows[-1]["t"]) - 5:.0f}s, drove {dist:.2f} m (loop ~3.7 m) | '
          f'mean {sum(c)/n:.2f} cm, median {c[n//2]:.2f}, p95 {c[int(n*.95)]:.2f}, max {c[-1]:.2f} cm | '
          f'<=2cm {100*sum(x <= 2 for x in c)/n:.0f}%, >5cm {100*sum(x > 5 for x in c)/n:.0f}% (first >5cm at t={first_off})')
