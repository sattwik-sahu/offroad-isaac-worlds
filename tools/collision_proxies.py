"""Collision proxies for animated (skinned) obstacles such as animals.

PhysX cannot collide against a skinned mesh, so every animated obstacle gets a few invisible boxes that ride on its
animated transform:

  <root>                    Xform with time-sampled xformOps (the walk / turn animation)
      RigidBodyAPI kinematicEnabled=true   -> PhysX follows the animated pose every step; vehicles cannot push it
      PhysxContactReportAPI                -> contact events for evaluation (collision counts, time of impact)
    <root>/Model            the character (scaled / rotated model space)
      CollisionProxy/Seg_k  Cube, purpose=guide (never rendered, never seen by RTX cameras / LiDAR), CollisionAPI

The boxes are fitted to the model's rest-pose points: the body is cut into `n_seg` slices along its length and each
slice gets the box that bounds its points (legs reach down to the feet, so the whole silhouette blocks).
"""
import numpy as np
from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics


def segment_boxes(pts, length_axis, up_axis, n_seg=4, shrink=0.92):
    """Axis-aligned boxes (centre, size) in model space covering `pts`, sliced along `length_axis`."""
    pts = np.asarray(pts, float)
    lo, hi = pts[:, length_axis].min(), pts[:, length_axis].max()
    edges = np.linspace(lo, hi, n_seg + 1)
    boxes = []
    for a, b in zip(edges[:-1], edges[1:]):
        p = pts[(pts[:, length_axis] >= a) & (pts[:, length_axis] <= b)]
        if len(p) < 20:
            continue
        mn, mx = np.percentile(p, 1, axis=0), np.percentile(p, 99, axis=0)
        mn[length_axis], mx[length_axis] = a, b
        c = (mn + mx) / 2
        size = (mx - mn) * shrink
        size[length_axis] = (b - a)              # slices touch: no gaps between boxes
        size[up_axis] = mx[up_axis] - mn[up_axis]
        boxes.append((c, np.maximum(size, 1e-3)))
    return boxes


def add_proxy(stage, root_path, model_path, pts, length_axis, up_axis, n_seg=4):
    """Make `root_path` a kinematic body and put box colliders (model space) under `model_path`."""
    root = stage.GetPrimAtPath(root_path)
    rb = UsdPhysics.RigidBodyAPI.Apply(root)
    rb.CreateKinematicEnabledAttr(True)
    cr = PhysxSchema.PhysxContactReportAPI.Apply(root)
    cr.CreateThresholdAttr(0.0)
    UsdGeom.Scope.Define(stage, f"{model_path}/CollisionProxy")
    out = []
    for k, (c, size) in enumerate(segment_boxes(pts, length_axis, up_axis, n_seg)):
        cube = UsdGeom.Cube.Define(stage, f"{model_path}/CollisionProxy/Seg_{k}")
        cube.CreateSizeAttr(1.0)
        cube.CreatePurposeAttr(UsdGeom.Tokens.guide)
        cube.AddTranslateOp().Set(Gf.Vec3d(*map(float, c)))
        cube.AddScaleOp().Set(Gf.Vec3f(*map(float, size)))
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        out.append(cube.GetPath())
    return out
