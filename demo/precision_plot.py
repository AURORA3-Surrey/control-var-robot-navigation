# where the robot stopped around each target, from a run_session.py results csv

import argparse
import csv
import math
import sys
import matplotlib.pyplot as plt

p = argparse.ArgumentParser()
p.add_argument('results')
p.add_argument('prefix', nargs='?', default='', help='only labels starting with this')
p.add_argument('tol', nargs='?', type=float, default=5.0, help='[mm] circle drawn')
args = p.parse_args()

with open(args.results) as f:
    rows = [r for r in csv.DictReader(f)
            if r['status'] == 'reached' and r['label'].startswith(args.prefix)]
if not rows:
    sys.exit('no reached points with that label prefix')
dx = [(float(r['x']) - float(r['target_x'])) * 1000 for r in rows]
dy = [(float(r['y']) - float(r['target_y'])) * 1000 for r in rows]
miss = [math.hypot(a, b) for a, b in zip(dx, dy)]

plt.figure(figsize=(5, 5))
plt.gca().add_patch(plt.Circle((0, 0), args.tol, fill=False, linestyle='--', color='grey'))
plt.scatter(dx, dy, color='#356ef0')
plt.axis('square')
plt.xlim(-1.5 * args.tol, 1.5 * args.tol)
plt.ylim(-1.5 * args.tol, 1.5 * args.tol)
plt.xlabel('x error [mm]')
plt.ylabel('y error [mm]')
plt.title(f'{len(rows)} arrivals: mean {sum(miss) / len(miss):.1f} mm, worst {max(miss):.1f} mm')
plt.show()
