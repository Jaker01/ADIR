#!/usr/bin/env python3
import json, sys
f = sys.argv[1] if len(sys.argv) > 1 else 'waypoints.json'
wps = json.load(open(f))
xs = [w['x'] for w in wps]; ys = [w['y'] for w in wps]
cx = (max(xs) + min(xs)) / 2.0
cy = (max(ys) + min(ys)) / 2.0
for w in wps:
    w['x'] = round(w['x'] - cx, 4)
    w['y'] = round(w['y'] - cy, 4)
json.dump(wps, open(f, 'w'), indent=2)
print(f'Centrado: cx={cx:.3f}, cy={cy:.3f}. {len(wps)} waypoints.')
