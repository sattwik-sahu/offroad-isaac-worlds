"""Import a robot from a running ROS 2 robot_state_publisher into USD (Isaac Sim 6.2, isaacsim.ros2.urdf).

This is the scripted twin of the GUI menu  File > Import from ROS2 URDF Node  : the same RobotDefinitionReader
asks the node for its `robot_description` parameter, resolves package:// URLs through the ament index
(AMENT_PREFIX_PATH must contain the description package, e.g. your pixi environment), and the URDF importer writes
the robot USD.

    # terminal 1 (pixi shell, FastDDS):  ros2 run robot_state_publisher robot_state_publisher \
    #                                       --ros-args -p robot_description:="$(xacro warthog.urdf.xacro)"
    # terminal 2:
    AMENT_PREFIX_PATH=<pixi env prefix> ~/isaacsim/python.sh tools/import_urdf_from_ros.py \
        --out-dir robots/warthog/usd [--node robot_state_publisher]

Wheel joints (regex --wheels) get velocity drives (stiffness 0, damping --wheel-damping) so that a differential
controller can drive them; the base is floating (fix_base=False) because it is a mobile robot.
"""
import argparse
import os
import sys
import time

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--out-dir", required=True, help="directory for the generated USD (the importer names the file)")
ap.add_argument("--node", default="robot_state_publisher", help="node that holds robot_description")
ap.add_argument("--wheels", default=".*wheel.*", help="regex of the wheel joints")
ap.add_argument("--wheel-damping", type=float, default=1.0e4, help="velocity drive damping (N m s / rad)")
ap.add_argument("--merge-fixed-joints", action="store_true", help="merge links joined by fixed joints")
ap.add_argument("--collision-type", default="Convex Hull")
ap.add_argument("--timeout", type=float, default=120.0)
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True})
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

enable_extension("isaacsim.ros2.bridge")
enable_extension("isaacsim.ros2.urdf")
app.update()

from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig  # noqa: E402
from isaacsim.ros2.urdf import RobotDefinitionReader  # noqa: E402

out_dir = os.path.abspath(args.out_dir)
os.makedirs(out_dir, exist_ok=True)
state = {"urdf": None, "found": False}


def on_description(urdf_path_or_doc, package_found):
    state["urdf"], state["found"] = urdf_path_or_doc, package_found


reader = RobotDefinitionReader()
reader.description_received_fn = on_description
reader.start_get_robot_description(args.node)
print(f"[import] waiting for robot_description from /{args.node} ...", flush=True)
t0 = time.time()
while state["urdf"] is None and time.time() - t0 < args.timeout:
    app.update()
if state["urdf"] is None:
    print(f"[import] ERROR: no robot_description from /{args.node} within {args.timeout:.0f} s "
          "(same ROS_DOMAIN_ID and RMW on both sides?)", flush=True)
    app.close()
    sys.exit(1)

urdf = state["urdf"]
if not os.path.exists(urdf):                 # the reader hands over the document (package:// already resolved)
    import re
    m = re.search(r'<robot[^>]*\bname="([^"]+)"', urdf)
    p = os.path.join(out_dir, f"{m.group(1) if m else 'robot'}.urdf")   # the importer names the USD after the file
    open(p, "w").write(urdf)
    urdf = p
print(f"[import] got the description ({'packages resolved' if state['found'] else 'NO package:// resolved'}): "
      f"{urdf}", flush=True)

cfg = URDFImporterConfig(
    urdf_path=urdf,
    usd_path=out_dir,
    merge_fixed_joints=args.merge_fixed_joints,
    collision_type=args.collision_type,
    fix_base=False,
    joint_target_type={args.wheels: "velocity"},
    override_joint_stiffness={args.wheels: 0.0},
    override_joint_damping={args.wheels: args.wheel_damping},
)
importer = URDFImporter()
importer.config = cfg
out = importer.import_urdf()
print(f"[import] wrote {out}", flush=True)
app.close()
