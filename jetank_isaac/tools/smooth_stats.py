"""wobble stats: yaw-rate magnitude and sign flips; progress = path length covered (net, from x,y smoothed)."""
import csv, math, sys
for f in sys.argv[1:]:
    r = [x for x in csv.DictReader(open(f)) if float(x['t']) >= 5]
    t = [float(x['t']) for x in r]; yaw = [float(x['yaw']) for x in r]
    xs = [float(x['x']) for x in r]; ys = [float(x['y']) for x in r]
    rate = []
    for i in range(1, len(r)):
        d = (yaw[i] - yaw[i - 1] + math.pi) % (2 * math.pi) - math.pi
        rate.append(d / max(t[i] - t[i - 1], 1e-3))
    # smooth over 0.5 s to remove frame noise
    k = 15
    sm = [sum(rate[i:i + k]) / k for i in range(0, len(rate) - k, k)]
    flips = sum(1 for i in range(1, len(sm)) if sm[i] * sm[i - 1] < 0 and abs(sm[i] - sm[i - 1]) > 0.3)
    # net progress: distance between points 1 s apart (removes wiggle)
    step = 30
    prog = sum(math.dist((xs[i], ys[i]), (xs[i + step], ys[i + step])) for i in range(0, len(r) - step, step))
    dur = t[-1] - t[0]
    print(f'{f.split(chr(92))[-1]}: mean |yaw rate| {sum(abs(a) for a in rate)/len(rate):.2f} rad/s, '
          f'big turn-direction flips {flips / dur * 60:.0f}/min, net speed {prog/dur:.3f} m/s')
