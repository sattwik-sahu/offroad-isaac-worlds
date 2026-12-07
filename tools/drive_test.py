"""Drive a wheeled robot through an off-road world and check that the physics behaves:

  terrain    drive along a route: does the chassis follow the undulating ground (height, pitch, roll)?
  tree       drive into a tree trunk          -> must stop (contact with /World/Obstacles/Trees/...)
  woody      drive into a woody shrub         -> must stop (stem-core collider)
  rock       drive into a boulder             -> must stop
  log        drive into a fallen log          -> must stop (or climb it if it is low)
  soft       drive through soft vegetation    -> must pass (no collider)
  pothole    drive into a negative obstacle   -> the chassis must sink below its ride height (terrain collider)
  animal     park in an animal's path         -> must be hit / pushed (kinematic proxy follows the animation)

Run:
  ~/isaacsim/python.sh tools/drive_test.py worlds/w6_snow_conifer \
      --robot robots/jackal/jackal_ros.usda \
      [--scenarios terrain,tree,woody,rock,log,soft,pothole,animal] [--frames out_dir] [--gui]

Writes <world>/nav/drive_test.json and prints a PASS / FAIL table.
The robot's own ROS 2 drive graph (if any) is deactivated; wheels are driven through their joint drives directly.
"""
import argparse
import json
import math
import os

ap = argparse.ArgumentParser()
ap.add_argument("world")
ap.add_argument("--robot", required=True, help="robot USD (wheeled, revolute wheel joints named *left* / *right*)")
ap.add_argument("--wheel-radius", type=float, default=0.098)
ap.add_argument("--track", type=float, default=0.37, help="left-right wheel separation (m)")
ap.add_argument("--scenarios", default="terrain,tree,woody,rock,log,soft,pothole,animal")
ap.add_argument("--frames", default=None, help="write chase-camera frames per scenario to this dir")
ap.add_argument("--gui", action="store_true")
ap.add_argument("--no-eggs", action="store_true", help="(debug) deactivate /World/EasterEggs")
ap.add_argument("--no-contacts", action="store_true", help="(debug) no contact report subscription")
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": not args.gui, "width": 960, "height": 540})

import numpy as np  # noqa: E402
import omni.physx  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, PhysicsSchemaTools, PhysxSchema, Usd, UsdGeom, UsdPhysics  # noqa: E402

W = os.path.abspath(args.world.rstrip("/"))
NAME = os.path.basename(W)
meta = json.load(open(f"{W}/nav/metadata.json"))
Hm = np.load(f"{W}/nav/heightmap.npy")
HALF = meta.get("half_size_m", (Hm.shape[0] - 1) * 0.25 / 2)
RES = 2 * HALF / (Hm.shape[0] - 1)


def ground(x, y):
    fx, fy = (x + HALF) / RES, (y + HALF) / RES
    i, j = int(np.clip(math.floor(fx), 0, Hm.shape[1] - 2)), int(np.clip(math.floor(fy), 0, Hm.shape[0] - 2))
    ax, ay = fx - i, fy - j
    return float((Hm[j, i] * (1 - ax) + Hm[j, i + 1] * ax) * (1 - ay) + (Hm[j + 1, i] * (1 - ax) + Hm[j + 1, i + 1] * ax) * ay)


ctx = omni.usd.get_context()
ctx.open_stage(f"{W}/{NAME}.usda")
while ctx.get_stage_loading_status()[2] > 0:
    app.update()
stage = ctx.get_stage()

if args.no_eggs and stage.GetPrimAtPath("/World/EasterEggs"):
    stage.GetPrimAtPath("/World/EasterEggs").SetActive(False)
robot = stage.DefinePrim("/World/Robots/TestRobot", "Xform")
robot.GetReferences().AddReference(os.path.abspath(args.robot))
for _ in range(5):
    app.update()
joints = [p for p in Usd.PrimRange(robot) if p.IsA(UsdPhysics.RevoluteJoint)]
left = [j for j in joints if "left" in j.GetName().lower()]
right = [j for j in joints if "right" in j.GetName().lower()]
chassis = next(p for p in Usd.PrimRange(robot) if p.HasAPI(UsdPhysics.RigidBodyAPI) and "wheel" not in p.GetName().lower())
for p in Usd.PrimRange(robot):                       # the robot's ROS graph would overwrite our wheel targets
    if p.GetTypeName() == "OmniGraph":
        p.SetActive(False)
PhysxSchema.PhysxContactReportAPI.Apply(chassis).CreateThresholdAttr(0.0)
for j in joints:
    PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(j.GetRelationship("physics:body1").GetTargets()[0]))\
        .CreateThresholdAttr(0.0)
rxf = UsdGeom.Xformable(robot)
rxf.ClearXformOpOrder()
op_t = rxf.AddTranslateOp()
op_r = rxf.AddRotateZOp()
op_t.Set(Gf.Vec3d(0, 0, 0))
op_r.Set(0.0)
SENSOR_LINKS = ("imu_link", "camera_link", "lidar_link")


def body_geometry_range(bbc, body):
    """World AABB of one rigid body's own geometry: skips nested rigid bodies and sensor mounts (cameras, LiDARs)."""
    r = Gf.Range3d()
    it = iter(Usd.PrimRange(body, Usd.TraverseInstanceProxies()))
    for q in it:
        if q != body and (q.HasAPI(UsdPhysics.RigidBodyAPI) or q.GetName() in SENSOR_LINKS
                          or q.GetTypeName() in ("Camera", "OmniLidar")):
            it.PruneChildren()
            continue
        if q.IsA(UsdGeom.Gprim):
            r.UnionWith(bbc.ComputeWorldBound(q).ComputeAlignedRange())
    return r


_rb = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render], useExtentsHint=False)
_rr = Gf.Range3d()
for _b in Usd.PrimRange(robot):
    if _b.HasAPI(UsdPhysics.RigidBodyAPI):
        _rr.UnionWith(body_geometry_range(_rb, _b))
Z_LOW = float(_rr.GetMin()[2])                       # lowest point of the robot below its frame
HALF_FOOT = 0.5 * float(max(_rr.GetSize()[0], _rr.GetSize()[1]))
print(f"[drive] robot footprint {_rr.GetSize()[0]:.2f} x {_rr.GetSize()[1]:.2f} m, lowest point {Z_LOW:+.3f} m", flush=True)
print(f"[drive] robot chassis {chassis.GetPath()}, wheels L={[j.GetName() for j in left]} R={[j.GetName() for j in right]}",
      flush=True)

contacts = []


def on_contact(headers, data):
    for h in headers:
        a = str(PhysicsSchemaTools.intToSdfPath(h.actor0))
        b = str(PhysicsSchemaTools.intToSdfPath(h.actor1))
        other = b if a.startswith("/World/Robots") else a
        if other.startswith("/World/Robots"):
            continue
        contacts.append((tl.get_current_time(), str(h.type), other))


sub = None if args.no_contacts else \
    omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(on_contact)
tl = omni.timeline.get_timeline_interface()

cam = None
if args.frames:
    import omni.replicator.core as rep
    from PIL import Image
    cam = UsdGeom.Camera.Define(stage, "/Render/Chase")
    cam.CreateFocalLengthAttr(18.0)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 500))
    cxf = UsdGeom.Xformable(cam.GetPrim())
    cop = cxf.AddTransformOp()
    import carb
    _cs = carb.settings.get_settings()                # the world's render settings (exposure, fog, ...)
    for k, v in stage.GetRootLayer().customLayerData.get("renderSettings", {}).items():
        _cs.set("/" + k.replace(":", "/"), list(v) if hasattr(v, "__len__") and not isinstance(v, str) else v)
    rp = rep.create.render_product("/Render/Chase", (960, 540))
    rgb = rep.AnnotatorRegistry.get_annotator("rgb")
    rgb.attach([rp])


def pose():
    m = UsdGeom.Xformable(chassis).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    p = m.ExtractTranslation()
    R = np.array(m.ExtractRotationMatrix())          # rows = local axes in world
    fwd, lft, up = R[0], R[1], R[2]
    yaw = math.atan2(fwd[1], fwd[0])
    pitch = math.degrees(math.asin(np.clip(fwd[2], -1, 1)))
    roll = math.degrees(math.asin(np.clip(lft[2], -1, 1)))
    return np.array([p[0], p[1], p[2]]), yaw, pitch, roll


def set_wheels(v, w=0.0):
    """Differential drive: v (m/s) forward, w (rad/s) yaw rate."""
    vl, vr = v - w * args.track / 2, v + w * args.track / 2
    for j in left:
        j.GetAttribute("drive:angular:physics:targetVelocity").Set(math.degrees(vl / args.wheel_radius))
    for j in right:
        j.GetAttribute("drive:angular:physics:targetVelocity").Set(math.degrees(vr / args.wheel_radius))


def run(name, start_xy, heading, seconds, v, t0=0.0, frames_dir=None, w_fn=None, goal=None):
    """goal: steer (P control on heading) toward this xy until 0.3 m before it, then hold the heading."""
    """Place the robot, play from timeline time t0, drive; return the trajectory."""
    tl.stop()
    app.update()
    contacts.clear()
    x, y = start_xy
    gz = max(ground(x + dx, y + dy) for dx in (-HALF_FOOT, 0, HALF_FOOT) for dy in (-HALF_FOOT, 0, HALF_FOOT))
    op_t.Set(Gf.Vec3d(x, y, gz - Z_LOW + 0.03))
    op_r.Set(math.degrees(heading))
    set_wheels(0.0)
    tl.set_current_time(t0)
    tl.play()
    for _ in range(30):                           # settle on the ground
        app.update()
    traj = []
    n = int(seconds * 60)
    for i in range(n):
        w = w_fn(i / 60.0) if w_fn else 0.0
        if goal is not None:
            p_, yaw_, _, _ = pose()
            dg = np.asarray(goal) - p_[:2]
            if np.linalg.norm(dg) > 0.8:
                err = (math.atan2(dg[1], dg[0]) - yaw_ + math.pi) % (2 * math.pi) - math.pi
                w = float(np.clip(2.0 * err, -1.0, 1.0))
        set_wheels(v, w)
        app.update()
        if i % 6 == 0:
            p, yaw, pitch, roll = pose()
            traj.append(dict(t=round(i / 60.0, 2), x=float(p[0]), y=float(p[1]), z=float(p[2]),
                             g=ground(p[0], p[1]), yaw=math.degrees(yaw), pitch=pitch, roll=roll))
            if cam is not None and frames_dir and i % 12 == 0:
                # low chase camera: under the tree branches, above the ferns
                back = p - 2.8 * np.array([math.cos(yaw), math.sin(yaw), 0]) + np.array([0, 0, 1.1])
                back[2] = max(back[2], ground(back[0], back[1]) + 0.9)
                M = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*back), Gf.Vec3d(*(p + 1.2 * np.array([math.cos(yaw), math.sin(yaw), 0]) + np.array([0, 0, 0.15]))), Gf.Vec3d(0, 0, 1))
                cop.Set(M.GetInverse())
                rep.orchestrator.step(rt_subframes=2, pause_timeline=False, delta_time=0.0)   # keep physics running
                im = np.asarray(rgb.get_data())
                if im.ndim == 3:
                    os.makedirs(frames_dir, exist_ok=True)
                    Image.fromarray(im[:, :, :3]).save(f"{frames_dir}/{name}_{i // 12:04d}.jpg", quality=88)
    set_wheels(0.0)
    tl.pause()
    return traj, list(contacts)


def obstacle_prims(group):
    root = stage.GetPrimAtPath(f"/World/Obstacles/{group}")
    return [p for p in root.GetChildren()] if root else []


def xy_of(p):
    return np.array(UsdGeom.Xformable(p).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation())[:2]


_bbc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.guide], useExtentsHint=False)


def collider_box(p):
    """(centre_xy, half_size_xy, height) of the prim's collision geometry (purpose=guide), or None."""
    cols = [q for q in Usd.PrimRange(p, Usd.TraverseInstanceProxies()) if q.HasAPI(UsdPhysics.CollisionAPI)]
    if not cols:
        return None
    r = Gf.Range3d()
    for q in cols:
        r.UnionWith(_bbc.ComputeWorldBound(q).ComputeAlignedRange())
    mn, mx = np.array(r.GetMin()), np.array(r.GetMax())
    return ((mn[:2] + mx[:2]) / 2, (mx[:2] - mn[:2]) / 2, float(mx[2] - mn[2]))


# ------------------------------------------------------------------ collider index of every static/dynamic obstacle
OBS = []                    # (prim, group, centre_xy, radius, height)
for root_path in ("/World/Obstacles", "/World/Debris"):
    rp = stage.GetPrimAtPath(root_path)
    for grp in (rp.GetChildren() if rp else []):
        for p in grp.GetChildren():
            box = collider_box(p)
            if box is not None:
                OBS.append((p, grp.GetName(), box[0], float(max(box[1])), box[2]))
OC = np.array([o[2] for o in OBS]) if OBS else np.zeros((0, 2))
OR = np.array([o[3] for o in OBS]) if OBS else np.zeros(0)
HOLES = [(np.array(o["xy"]), 0.5 * max(o["size_m"])) for o in meta.get("negative_obstacles", [])]
print(f"[drive] collider index: {len(OBS)} obstacles", flush=True)


def corridor_clear(p0, p1, margin=0.5, skip=None, holes=True):
    """True if a robot driving p0 -> p1 stays `margin` m away from every collider (and negative obstacle)."""
    d = p1 - p0
    L2 = float(d @ d) + 1e-9
    t = np.clip(((OC - p0) @ d) / L2, 0, 1)
    dist = np.linalg.norm(OC - (p0 + t[:, None] * d), axis=1) - OR
    if skip is not None:
        dist[skip] = 1e9
    if np.any(dist < margin):
        return False
    if holes:
        for c, r in HOLES:
            tt = np.clip(((c - p0) @ d) / L2, 0, 1)
            if np.linalg.norm(c - (p0 + tt * d)) < r + 1.0:
                return False
    return abs(p0[0]) < HALF - 6 and abs(p0[1]) < HALF - 6 and abs(p1[0]) < HALF - 6 and abs(p1[1]) < HALF - 6


def touched(cts, prefix=None):
    roots = set()
    for (_, _, o) in cts:
        if o.startswith("/World/Terrain"):
            continue
        parts = o.split("/")
        roots.add("/".join(parts[:5]) if len(parts) > 4 else o)
    return sorted(r for r in roots if prefix is None or not r.startswith(prefix))


def pick_target(group, min_h=0.0):
    """An obstacle of `group` whose 5 m approach corridor is clear of every other collider, on gentle ground."""
    best = None
    pool = [(k, o) for k, o in enumerate(OBS) if o[1] == group]
    if not pool:                                   # a class without colliders (soft vegetation): use its position
        pool = [(None, (p, group, xy_of(p), 0.3, 1.0)) for p in obstacle_prims(group)]
    for k, (p, g, c, r, h) in pool:
        if h < min_h:
            continue
        for a in np.linspace(0, 2 * np.pi, 16, endpoint=False):
            u = np.array([math.cos(a), math.sin(a)])
            start = c + u * (r + 4.5)
            if not corridor_clear(start, c, margin=0.8 * HALF_FOOT + 0.45, skip=k):
                continue
            zs = np.array([ground(*(start + (c - start) * f)) for f in np.linspace(0, 1, 25)])
            step = np.max(np.abs(np.diff(zs))) / ((r + 4.5) / 24)
            slope = abs(zs[0] - zs[-1]) / (r + 4.5)
            if slope < 0.2 and step < 0.3 and (best is None or slope + step < best[0]):
                best = (slope + step, p, c, u, r)
    return best


route = np.array(max(meta["route_check"], key=lambda r: r["path_len_m"])["path"])
results = {}
want = args.scenarios.split(",")
fr = args.frames

if "terrain" in want:
    # the straight, collider-free 20 m stretch near the routes with the most relief
    best = None
    for rc in meta["route_check"]:
        P = np.array(rc["path"])
        s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
        for k0 in range(0, len(P), 4):
            for L in (20.0, 14.0):
                k1 = int(np.searchsorted(s, s[k0] + L))
                if k1 >= len(P):
                    continue
                p0, p1 = P[k0], P[k0] + (P[k1] - P[k0]) / np.linalg.norm(P[k1] - P[k0]) * L
                if not corridor_clear(p0, p1, margin=0.8 * HALF_FOOT + 0.35):
                    continue
                zs = np.array([ground(*(p0 + (p1 - p0) * f)) for f in np.linspace(0, 1, 41)])
                if np.max(np.abs(np.diff(zs))) / (L / 40) > 0.35:          # > ~19 deg somewhere: not a fair test
                    continue
                score = L + 10 * np.ptp(zs)
                if best is None or score > best[0]:
                    best = (score, p0, p1, L)
                break
    if best is None:
        results["terrain"] = dict(skipped="no clear straight stretch")
    else:
        _, P0, P1, L = best
        hd = math.atan2(*(P1 - P0)[::-1])
        v = 1.5
        traj, cts = run("terrain", P0, hd, L / v + 1.0, v, frames_dir=fr, goal=P1 + (P1 - P0) / L * 3.0)
        z_off = np.array([r["z"] - r["g"] for r in traj[5:]])
        gz = np.array([r["g"] for r in traj[5:]])
        dist = float(np.hypot(traj[-1]["x"] - traj[0]["x"], traj[-1]["y"] - traj[0]["y"]))
        tp = []
        for r in traj[5:]:
            u = np.array([math.cos(math.radians(r["yaw"])), math.sin(math.radians(r["yaw"]))])
            p = np.array([r["x"], r["y"]])
            tp.append(math.degrees(math.atan2(ground(*(p + 0.25 * u)) - ground(*(p - 0.25 * u)), 0.5)))
        perr = np.abs(np.array(tp) - np.array([r["pitch"] for r in traj[5:]]))
        results["terrain"] = dict(
            planned_m=round(L, 1), distance_m=round(dist, 1), ground_z_range_m=round(float(np.ptp(gz)), 2),
            chassis_minus_ground_m=[round(float(z_off.min()), 3), round(float(z_off.max()), 3)],
            terrain_pitch_range_deg=round(float(np.ptp(tp)), 1),
            chassis_pitch_range_deg=round(float(np.ptp([r["pitch"] for r in traj[5:]])), 1),
            pitch_err_median_deg=round(float(np.median(perr)), 2), touched=touched(cts),
            ok=bool(dist > 0.8 * L and np.ptp(z_off) < 0.1 and np.median(perr) < 3.0),
            trajectory=traj[::2])
    print("[drive] terrain", {k: v for k, v in results["terrain"].items() if k != "trajectory"}, flush=True)


def hit_test(name, group, expect_stop=True, v=1.2, min_h=0.6, climbable=False):
    tgt = pick_target(group, min_h=min_h if expect_stop else 0.0)
    if tgt is None:
        results[name] = dict(skipped=f"no {group} (collider >= {min_h if expect_stop else 0} m tall) "
                                     f"with a clear approach")
        print("[drive]", name, results[name], flush=True)
        return
    _, prim, c, u, r = tgt
    box = collider_box(prim) or (c, np.array([r, r]), 0.0)
    r_in = float(min(box[1]))
    start = c + u * (r + 4.5)
    traj, cts = run(name, start, math.atan2(-u[1], -u[0]), (r + 4.5 + 2.5) / v, v, frames_dir=fr, goal=c)
    P = np.array([[q["x"], q["y"]] for q in traj])
    end = P[-1]
    beyond = float(np.dot(end - c, -u))                                # > 0: past the obstacle centre
    hit = [o for (_, _, o) in cts if o.startswith(str(prim.GetPath()))]
    speed_end = float(np.linalg.norm(P[-1] - P[-4]) / (traj[-1]["t"] - traj[-4]["t"]))
    lateral = float(abs(np.cross(-u, end - start)))
    if expect_stop:
        passed = beyond > r_in
        if passed and climbable and len(hit) > 0:
            zmax = max(q["z"] - q["g"] for q in traj)
            outcome = f"climbed over (chassis up to {zmax:.2f} m above ground)"
        else:
            outcome = "passed through" if passed else ("stopped" if speed_end < 0.2 else
                                                         ("deflected" if lateral > 0.3 else "pushing"))
        ok = len(hit) > 0 and (not passed or climbable)
    else:
        outcome = "drove through" if beyond > 1.0 else "blocked"
        ok = outcome == "drove through"
    results[name] = dict(target=str(prim.GetPath()), collider_half_xy_m=[round(float(x), 2) for x in box[1]],
                         collider_h_m=round(box[2], 2), outcome=outcome,
                         closest_centre_dist_m=round(float(np.min(np.linalg.norm(P - c, axis=1))), 2),
                         end_speed_ms=round(speed_end, 3), contacts_with_target=len(hit),
                         touched=touched(cts), ok=bool(ok))
    print("[drive]", name, results[name], flush=True)


if "tree" in want:
    hit_test("tree", "Trees")
if "woody" in want:
    hit_test("woody", "WoodyShrubs")
if "rock" in want:
    hit_test("rock", "Rocks")
if "log" in want:
    hit_test("log", "Logs", min_h=0.3, climbable=True)    # a low log may be climbed: it must still collide
if "soft" in want:
    hit_test("soft", "SoftVegetation", expect_stop=False)

if "pothole" in want and meta.get("negative_obstacles"):
    cand = []
    for o in meta["negative_obstacles"]:
        c = np.array(o["xy"])
        base = o["yaw_deg"] + (90 if o["kind"] == "ditch" else 0)
        for da in ((0, 180) if o["kind"] == "ditch" else range(0, 360, 45)):
            a = math.radians(base + da)
            u = np.array([math.cos(a), math.sin(a)])
            if corridor_clear(c + u * 5.0, c - u * 1.0, margin=0.8 * HALF_FOOT + 0.3, holes=False):
                cand.append((o["size_m"][1], o, c, u))
                break
    if cand:
        _, o, c, u = min(cand, key=lambda t: t[0])                      # the narrowest reachable one
        traj, cts = run("pothole", c + u * 5.0, math.atan2(-u[1], -u[0]), 7.0, 1.0, frames_dir=fr, goal=c - u * 2.0)
        zmin_rel = min(q["z"] - o["rim_z"] for q in traj)
        end = np.array([traj[-1]["x"], traj[-1]["y"]])
        drop = float(-Z_LOW - zmin_rel)               # how far the chassis sank below its ride height on the rim
        results["pothole"] = dict(kind=o["kind"], xy=o["xy"], depth_m=o["depth_m"], width_m=o["size_m"][1],
                                  chassis_drop_m=round(drop, 2),
                                  end_dist_from_centre_m=round(float(np.linalg.norm(end - c)), 2),
                                  touched=touched(cts), ok=bool(drop > 0.15))
    else:
        results["pothole"] = dict(skipped="no negative obstacle with a clear approach")
    print("[drive] pothole", results["pothole"], flush=True)

if "animal" in want:
    animals = [e for e in meta.get("easter_eggs", []) if e.get("kind") in ("moose", "spinosaurus")]
    eg = stage.GetPrimAtPath("/World/EasterEggs")
    movers = [p for p in (eg.GetChildren() if eg else []) if p.HasAPI(UsdPhysics.RigidBodyAPI)
              and UsdGeom.Xformable(p).TransformMightBeTimeVarying()]
    if movers:
        prim = next((p for p in movers if p.GetName() in ("Moose", "Spinosaurus")), movers[0])
        # where is the animal at t = 4 s (timeline)? park the robot there and start the clip at t = 1 s
        fps = stage.GetTimeCodesPerSecond()
        p4 = np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode(4.0 * fps)).ExtractTranslation())
        p3 = np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode(3.0 * fps)).ExtractTranslation())
        hd = math.atan2(*(p4 - p3)[:2][::-1]) + math.pi / 2
        traj, cts = run("animal", p4[:2], hd, 6.0, 0.0, t0=1.0, frames_dir=fr)
        hit = [o for (_, _, o) in cts if o.startswith(str(prim.GetPath()))]
        moved = float(np.hypot(traj[-1]["x"] - traj[0]["x"], traj[-1]["y"] - traj[0]["y"]))
        pa = np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode(tl.get_current_time() * fps))
                      .ExtractTranslation())
        results["animal"] = dict(animal=str(prim.GetPath()), contacts=len(hit), robot_pushed_m=round(moved, 2),
                                 ok=bool(len(hit) > 0))
        print("[drive] animal", results["animal"], flush=True)
    else:
        results["animal"] = dict(skipped="no animated animals with a collision proxy in this world")

tl.stop()
out_json = f"{W}/nav/drive_test.json"
merged = json.load(open(out_json)) if os.path.exists(out_json) else {}
merged.update(results)                            # keep the scenarios this run did not repeat
merged["robot"] = os.path.abspath(args.robot)
json.dump(merged, open(out_json, "w"), indent=1)
print("\n[drive] SUMMARY " + NAME)
for k, v in results.items():
    print(f"[drive]   {k:8s} {'PASS' if v.get('ok') else 'SKIP' if 'skipped' in v else 'FAIL'}", flush=True)
if args.gui:
    while app.is_running():
        app.update()
app.close()
