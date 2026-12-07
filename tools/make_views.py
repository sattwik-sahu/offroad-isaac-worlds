"""Derive preview / benchmark camera views from worlds/<name>/nav/metadata.json.

Run: kpy tools/make_views.py worlds/<name>   -> worlds/<name>/nav/views.json, bench_views.json
Views: robot-eye (1.0 m) at spawn, along each route at 1/3 and 2/3, plus 2 elevated overviews.
"""
import json
import math
import sys

import numpy as np

wdir = sys.argv[1].rstrip("/")
m = json.load(open(f"{wdir}/nav/metadata.json"))
sx, sy = m["spawn"]["xy"]
sz = m["spawn"]["z"]
yaw = math.radians(m["spawn"]["yaw_deg"])
eye_h = 1.0
H = np.load(f"{wdir}/nav/heightmap.npy")
res = m["terrain"]["res_m"]
half = m["size_m"] / 2


def hz(x, y):
    i = int(np.clip(round((x + half) / res), 0, H.shape[1] - 1))
    j = int(np.clip(round((y + half) / res), 0, H.shape[0] - 1))
    return float(H[j, i])


views = [dict(name="spawn_robot_eye", eye=[sx, sy, sz + eye_h],
              target=[sx + 20 * math.cos(yaw), sy + 20 * math.sin(yaw), sz + eye_h - 0.5], focal=14)]
bench = [views[0]]
for k, r in enumerate(m["route_check"]):
    p = np.array(r["path"])
    if len(p) < 6:
        continue
    for frac in (0.35, 0.7):
        i = int(frac * (len(p) - 1))
        a, b = p[i], p[min(i + 3, len(p) - 1)]
        d = (b - a) / (np.linalg.norm(b - a) + 1e-9)
        z = m["spawn"]["z"]
        views.append(dict(name=f"route{k}_{int(frac*100)}", eye=[float(a[0]), float(a[1]), None],
                          target=[float(a[0] + 20 * d[0]), float(a[1] + 20 * d[1]), None], focal=14))
    # benchmark path: drive along the first two routes at robot height
    if k < 2:
        for i in range(0, len(p), max(1, len(p) // 12)):
            a, b = p[i], p[min(i + 3, len(p) - 1)]
            d = (b - a) / (np.linalg.norm(b - a) + 1e-9)
            bench.append(dict(name=f"b{k}_{i}", eye=[float(a[0]), float(a[1]), None],
                              target=[float(a[0] + 20 * d[0]), float(a[1] + 20 * d[1]), None], focal=14))
views.append(dict(name="overview_sw", eye=[-1.25 * half, -1.25 * half, 0.6 * half], target=[0.0, 0.0, 0.0], focal=18))
views.append(dict(name="overview_ne", eye=[1.1 * half, 1.2 * half, 0.35 * half], target=[0.1 * half, 0.1 * half, 0.0], focal=18))
views.append(dict(name="spawn_elevated", eye=[sx - 12 * math.cos(yaw), sy - 12 * math.sin(yaw), sz + 7.0],
                  target=[sx + 25 * math.cos(yaw), sy + 25 * math.sin(yaw), sz], focal=16))
for v in views + bench:
    if v["eye"][2] is None:
        v["eye"][2] = hz(v["eye"][0], v["eye"][1]) + eye_h
        v["target"][2] = hz(v["target"][0], v["target"][1]) + eye_h - 0.3
json.dump(views, open(f"{wdir}/nav/views.json", "w"), indent=1)
json.dump(bench, open(f"{wdir}/nav/bench_views.json", "w"), indent=1)
print(len(views), "views,", len(bench), "bench waypoints")
