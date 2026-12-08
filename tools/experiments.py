"""Spawn / goal pairs for navigation experiments: worlds/<w>/nav/experiments.yaml.

    python tools/experiments.py worlds/w2_woodland_dry [--pairs 8] [--robot-radius 0.9]
    python tools/experiments.py --all

Works on any built world: it reads nav/occupancy.{png,yaml}, nav/heightmap.npy and nav/metadata.json.

What makes a point usable
  * free in the occupancy map (static colliders, open water, negative obstacles and slopes above the world's limit
    are occupied; the map is already inflated by 0.4 m) after inflating it further to --robot-radius,
  * flat (ground slope < --max-spawn-slope within the robot footprint) and at least --clearance metres from the
    nearest occupied cell, so a robot can be dropped there,
  * not near an animated character / animal, not within 4 m of the boundary walls,
  * in the largest connected free region of the map.

Pairs s1/g1, s2/g2, ... are then chosen so that every goal is reachable from its spawn (Dijkstra on the inflated
map, path length between --min-path and --max-path metres) and the points are spread over the whole map.
s1 is the world's spawn pad. Because all points lie in one connected region, any s_i -> g_j is reachable too;
`path_m` lists the shortest-path length for every combination.

Outputs
  nav/experiments.yaml        the pairs (read by `pixi run sim ... start:=s3`)
  nav/experiments_paths.json  the reference shortest path of each pair (x, y every ~1 m)
  nav/experiments.png         top-down overview: spawns green, goals yellow, paths blue
"""
import argparse
import glob
import json
import math
import os

import numpy as np
import yaml
from PIL import Image, ImageDraw
from scipy import ndimage
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))


def load_world(wdir):
    nav = os.path.join(wdir, "nav")
    meta = json.load(open(os.path.join(nav, "metadata.json")))
    oy = yaml.safe_load(open(os.path.join(nav, "occupancy.yaml")))
    img = np.array(Image.open(os.path.join(nav, oy["image"]) if not os.path.isabs(oy["image"]) else oy["image"]))
    occ = (img < 128)[::-1]                                   # row 0 = lowest y
    res, origin = float(oy["resolution"]), oy["origin"][:2]
    H = np.load(os.path.join(nav, "heightmap.npy"))
    return meta, occ, res, origin, H


def slope_deg(H, hres, n, res, origin, half):
    gy, gx = np.gradient(np.nan_to_num(H, nan=float(np.nanmean(H))), hres)
    s = np.degrees(np.arctan(np.hypot(gx, gy)))
    k = int(round(res / hres))
    s = ndimage.maximum_filter(s, size=k + 1)                 # worst slope inside each map cell
    idx = np.clip(np.round((origin[0] + np.arange(n) * res + half) / hres).astype(int), 0, H.shape[0] - 1)
    return s[np.ix_(idx, idx)]


def graph(free, cost, res):
    n = free.shape[0]
    rows, cols, vals = [], [], []
    for di, dj in ((0, 1), (1, 0), (1, 1), (1, -1)):
        J, I = np.meshgrid(np.arange(0, n - di), np.arange(max(0, -dj), n - max(0, dj)), indexing="ij")
        a, b = (J * n + I).ravel(), ((J + di) * n + (I + dj)).ravel()
        ok = free.ravel()[a] & free.ravel()[b]
        w = 0.5 * (cost.ravel()[a] + cost.ravel()[b]) * res * (math.sqrt(2) if di and dj else 1.0)
        rows += [a[ok], b[ok]]
        cols += [b[ok], a[ok]]
        vals += [w[ok], w[ok]]
    rows, cols, vals = map(np.concatenate, (rows, cols, vals))
    return csr_matrix((vals, (rows, cols)), shape=(n * n, n * n))


def path_from(pred, k, n):
    out = []
    while k >= 0:
        out.append(k)
        k = pred[k]
    return out[::-1]


def build(wdir, pairs=8, robot_radius=0.9, clearance=1.5, max_spawn_slope=8.0, min_path=45.0, max_path=120.0,
          seed=0):
    meta, occ, res, origin, H = load_world(wdir)
    n = occ.shape[0]
    half = meta["size_m"] / 2
    hres = meta["terrain"].get("res_m", 0.25)
    xs = origin[0] + np.arange(n) * res
    X, Y = np.meshgrid(xs, xs, indexing="xy")

    extra = max(robot_radius - 0.4, 0.0)                      # occupancy.png is already inflated by 0.4 m
    r = int(math.ceil(extra / res))
    disk = np.hypot(*np.mgrid[-r:r + 1, -r:r + 1]) <= r + 1e-6 if r else np.ones((1, 1), bool)
    blocked = ndimage.binary_dilation(occ, structure=disk)
    free = ~blocked & (np.abs(X) < half - 1.0) & (np.abs(Y) < half - 1.0)

    lab, nl = ndimage.label(free, structure=np.ones((3, 3)))
    if nl == 0:
        raise RuntimeError("no free space")
    main = lab == (np.argmax(np.bincount(lab.ravel())[1:]) + 1)

    sl = slope_deg(H, hres, n, res, origin, half)
    clear = ndimage.distance_transform_edt(~blocked) * res
    cand = main & (clear >= clearance) & (sl < max_spawn_slope) & (np.abs(X) < half - 4) & (np.abs(Y) < half - 4)
    keep_out = []
    for e in meta.get("easter_eggs", []) or []:              # animated characters / animals move: keep away
        if "xy" in e:
            keep_out.append((e["xy"][0], e["xy"][1], max(8.0, 0.8 * float(e.get("height", 0) or 0))))
    for (x, y, rr) in keep_out:
        cand &= np.hypot(X - x, Y - y) > rr

    obst = ndimage.distance_transform_edt(~occ) * res + 0.4    # distance from a cell to the nearest obstacle edge
    cost = 1.0 + (sl / 15.0) ** 2 + 2.0 * np.exp(-(obst - robot_radius) / 1.0)   # prefer slack around obstacles
    G = graph(main, cost, res)
    G1 = graph(main, np.ones_like(cost), res)                 # pure distance, to pick goals by path length
    ij = lambda q: (int(round((q[1] - origin[1]) / res)), int(round((q[0] - origin[0]) / res)))  # noqa: E731
    xy = lambda j, i: (float(xs[i]), float(xs[j]))                                                # noqa: E731

    def snap(q):
        d = np.hypot(X - q[0], Y - q[1])
        d[~cand] = np.inf
        j, i = np.unravel_index(np.argmin(d), d.shape)
        return j, i

    rng = np.random.default_rng(seed)
    cj, ci = np.nonzero(cand)
    spawns, goals, recs = [], [], []
    sp0 = meta["spawn"]["xy"]
    first = snap(sp0)
    for k in range(pairs):
        chosen = spawns + goals
        if k == 0:
            s = first
        else:                                                 # farthest-point sampling over earlier points
            dmin = np.full(len(cj), np.inf)
            for (j, i) in chosen:
                dmin = np.minimum(dmin, np.hypot(cj - j, ci - i))
            dmin += rng.uniform(0, 2.0, len(dmin))
            o = int(np.argmax(dmin))
            s = (cj[o], ci[o])
        si = s[0] * n + s[1]
        dist, pred = dijkstra(G, indices=si, return_predecessors=True)
        D = dijkstra(G1, indices=si)[cj * n + ci]
        lo, hi = min_path, max_path
        ok = np.zeros(len(cj), bool)
        for _ in range(6):
            ok = np.isfinite(D) & (D >= lo) & (D <= hi)
            if ok.sum() > 5:
                break
            lo, hi = lo * 0.8, hi * 1.2
        if not ok.any():
            continue
        dmin = np.full(len(cj), np.inf)
        for (j, i) in chosen + [s]:
            dmin = np.minimum(dmin, np.hypot(cj - j, ci - i))
        score = np.where(ok, dmin + rng.uniform(0, 2.0, len(dmin)), -1)
        o = int(np.argmax(score))
        g = (cj[o], ci[o])
        pth = path_from(pred, g[0] * n + g[1], n)
        P = np.array([xy(k_ // n, k_ % n) for k_ in pth])
        ahead = P[min(len(P) - 1, int(5.0 / res))]
        sx, sy = xy(*s)
        yaw = math.degrees(math.atan2(ahead[1] - sy, ahead[0] - sx))
        seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
        path_len = float(seg.sum())
        sl_path = float(max(sl[k_ // n, k_ % n] for k_ in pth))
        clr_path = float(min(obst[k_ // n, k_ % n] for k_ in pth))
        spawns.append(s)
        goals.append(g)
        recs.append(dict(yaw=yaw, path=P, path_len=path_len, max_slope=sl_path, min_clear=clr_path))

    # every spawn -> every goal
    def geo_len(pred, g):
        pth = path_from(pred, g[0] * n + g[1], n)
        P = np.array([xy(k_ // n, k_ % n) for k_ in pth])
        return round(float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum()), 1)

    allp = {}
    for a, s in enumerate(spawns):
        dist, pred = dijkstra(G, indices=s[0] * n + s[1], return_predecessors=True)
        allp[f"s{a + 1}"] = {f"g{b + 1}": (geo_len(pred, g) if np.isfinite(dist[g[0] * n + g[1]]) else None)
                             for b, g in enumerate(goals)}

    def z_at(x, y):
        i = int(np.clip(round((x + half) / hres), 0, H.shape[1] - 1))
        j = int(np.clip(round((y + half) / hres), 0, H.shape[0] - 1))
        return round(float(H[j, i]), 3)

    points, plist, paths = {}, [], {}
    for k, (s, g, rc) in enumerate(zip(spawns, goals, recs), 1):
        sx, sy = xy(*s)
        gx, gy = xy(*g)
        points[f"s{k}"] = dict(x=round(sx, 2), y=round(sy, 2), z=z_at(sx, sy), yaw_deg=round(rc["yaw"], 1))
        points[f"g{k}"] = dict(x=round(gx, 2), y=round(gy, 2), z=z_at(gx, gy))
        straight = math.hypot(gx - sx, gy - sy)
        plist.append(dict(spawn=f"s{k}", goal=f"g{k}", path_m=round(rc["path_len"], 1), straight_m=round(straight, 1),
                          tortuosity=round(rc["path_len"] / max(straight, 1e-6), 2),
                          max_slope_deg=round(rc["max_slope"], 1), min_clearance_m=round(rc["min_clear"], 2)))
        P = rc["path"][::max(1, int(1.0 / res))]
        paths[f"s{k}-g{k}"] = [[round(float(a), 2), round(float(b), 2)] for a, b in P]

    doc = dict(
        world=meta["name"],
        frame="world (metres; z = ground height, spawn the robot a few cm above it; yaw_deg faces along the path)",
        robot_radius_m=robot_radius,
        checks=dict(clearance_m=clearance, max_spawn_slope_deg=max_spawn_slope, max_terrain_slope_deg="as nav/occupancy.yaml",
                    reachable="Dijkstra on nav/occupancy.png inflated to robot_radius_m"),
        points=points, pairs=plist, path_m=allp)
    nav = os.path.join(wdir, "nav")
    with open(os.path.join(nav, "experiments.yaml"), "w") as f:
        f.write(f"# Spawn/goal pairs for {meta['name']}  (generated by tools/experiments.py; regenerate, don't edit)\n")
        f.write("# Use: pixi run sim <world> <robot> s3   -> robot at s3 facing its path; drive to g3.\n")
        yaml.safe_dump(doc, f, sort_keys=False, default_flow_style=None, width=120)
    json.dump(paths, open(os.path.join(nav, "experiments_paths.json"), "w"))
    draw_overview(wdir, points, paths, half, H, hres, occ, origin, res)
    return doc


def draw_overview(wdir, points, paths, half, H, hres, occ, origin, res, W=960):
    """Hillshade + obstacles (dark red) + reference paths + labelled points."""
    Hn = np.nan_to_num(H, nan=float(np.nanmean(H)))
    gy, gx = np.gradient(Hn, hres)
    slp = np.arctan(np.hypot(gx, gy))
    asp = np.arctan2(-gx, gy)
    hs = np.clip(np.sin(0.7) * np.cos(slp) + np.cos(0.7) * np.sin(slp) * np.cos(np.radians(315) - asp), 0, 1)
    img = np.stack([hs] * 3, -1) * np.array([0.55, 0.62, 0.5]) + 0.25
    o = ndimage.zoom(occ.astype(float), H.shape[0] / occ.shape[0], order=0)[:H.shape[0], :H.shape[1]] > 0.5
    img[o] = img[o] * 0.35 + np.array([0.55, 0.12, 0.1]) * 0.65
    base = Image.fromarray((np.clip(img, 0, 1)[::-1] * 255).astype(np.uint8)).resize((W, W), Image.LANCZOS)
    px = lambda x, y: ((x + half) / (2 * half) * W, (half - y) / (2 * half) * W)  # noqa: E731
    d = ImageDraw.Draw(base)
    for key, P in paths.items():
        d.line([px(*q) for q in P], fill=(40, 120, 255), width=4)
    for name, p in points.items():
        x, y = px(p["x"], p["y"])
        col = (40, 220, 60) if name[0] == "s" else (255, 220, 0)
        d.ellipse([x - 9, y - 9, x + 9, y + 9], fill=col, outline=(0, 0, 0), width=2)
        d.text((x + 11, y - 10), name, fill=(255, 255, 255), stroke_width=3, stroke_fill=(0, 0, 0), font_size=22)
    base.save(os.path.join(wdir, "nav", "experiments.png"))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("worlds", nargs="*", help="world folders (worlds/<name>)")
    ap.add_argument("--all", action="store_true", help="every built world under worlds/")
    ap.add_argument("--pairs", type=int, default=8)
    ap.add_argument("--robot-radius", type=float, default=0.9, help="m; 0.9 covers a Warthog (1.5 m x 1.4 m)")
    ap.add_argument("--clearance", type=float, default=1.5, help="min distance of a point from obstacles (m)")
    ap.add_argument("--max-spawn-slope", type=float, default=8.0)
    ap.add_argument("--min-path", type=float, default=45.0)
    ap.add_argument("--max-path", type=float, default=120.0)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    ws = sorted(glob.glob(os.path.join(ROOT, "worlds", "*", "nav", "metadata.json"))) if a.all else \
        [os.path.join(w, "nav", "metadata.json") for w in a.worlds]
    if not ws:
        ap.error("give world folders or --all")
    for m in ws:
        w = os.path.dirname(os.path.dirname(m))
        doc = build(w, a.pairs, a.robot_radius, a.clearance, a.max_spawn_slope, a.min_path, a.max_path, a.seed)
        print(f"{doc['world']}: {len(doc['pairs'])} pairs, path {min(p['path_m'] for p in doc['pairs'])}-"
              f"{max(p['path_m'] for p in doc['pairs'])} m -> {os.path.relpath(w, os.getcwd())}/nav/experiments.yaml")


if __name__ == "__main__":
    main()
