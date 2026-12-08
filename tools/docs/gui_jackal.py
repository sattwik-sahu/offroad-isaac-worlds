"""Replays the Jackal GUI tutorial (docs/tutorials/jackal.md) in a real Isaac Sim window and screenshots each step.

It drives the same menus and dialogs a user clicks (omni.kit.ui_test, like Isaac Sim's own menu tests). Used to
produce the tutorial's screenshots and to check that the steps still work after an Isaac Sim update. You do not
need it to follow the tutorial.

    pixi run description jackal &                     # robot_state_publisher with the Jackal description
    mkdir -p /tmp/jackal_out                          # must exist: the importer writes <ROBOT_OUT>/jackal/
    SHOT_DIR=/tmp/shots ROBOT_OUT=/tmp/jackal_out \
      pixi run isaacsim --exec $PWD/tools/docs/gui_jackal.py --portable-root /tmp/isaac-portable

Steps that a user does by dragging in the Stage tree or typing in the Property panel (re-parenting a sensor,
entering a transform, adding nodes in the Action Graph editor) are done here with the equivalent omni.kit.commands /
OmniGraph calls; the screenshots show the result.
"""
import asyncio
import json
import math
import os
import traceback

import carb
import omni.kit.app
import omni.kit.commands
import omni.usd
from isaacsim.core.utils.extensions import enable_extension

OUT = os.environ["SHOT_DIR"]
ROBOT_OUT = os.environ["ROBOT_OUT"]
os.makedirs(OUT, exist_ok=True)
LOG = open(os.path.join(OUT, "log.txt"), "w")
app = omni.kit.app.get_app()
R = "/jackal"
G = f"{R}/ROS2"            # all graphs inside the robot, so they travel with it


def log(*a):
    LOG.write(" ".join(map(str, a)) + "\n")
    LOG.flush()


async def frames(n):
    for _ in range(n):
        await app.next_update_async()


async def shot(name):
    import omni.kit.renderer_capture as rc_mod
    rc = rc_mod.acquire_renderer_capture_interface()
    await frames(8)
    rc.capture_next_frame_swapchain(os.path.join(OUT, name + ".png"))
    await frames(5)
    rc.wait_async_capture()
    log("shot", name)


def labeled(win):
    """{label text: (kind, first value widget after it)} of a dialog, in on-screen order."""
    import omni.kit.ui_test as ui_test
    import omni.ui as ui
    kinds = {ui.StringField: "StringField", ui.FloatField: "FloatField", ui.IntField: "IntField",
             ui.ComboBox: "ComboBox", ui.CheckBox: "CheckBox", ui.ToolButton: "CheckBox"}
    def walk(ref):                         # depth-first = on-screen order
        yield ref
        for c in ref.find_all("*"):
            yield from walk(c)

    out, last = {}, None
    for r in walk(ui_test.find(f"{win}//Frame/VStack[0]")):
        w = r.widget
        if isinstance(w, ui.Label):
            last = w.text.strip()
            continue
        k = next((v for t, v in kinds.items() if isinstance(w, t)), None)
        if k and last and last not in out:
            out[last] = (k, r)
            last = None
    return out


def setf(fields, label, value):
    key = next((k for k in fields if k.lower() == label.lower()), None) or \
        next((k for k in fields if label.lower() in k.lower()), None)
    if key is None:
        raise KeyError(f"{label!r} not in {list(fields)}")
    kind, w = fields[key]
    if kind == "ComboBox":
        w.model.get_item_value_model().set_value(value)
    else:
        w.model.set_value(value)
    log(f"  set {key!r} = {value!r}")


async def dialog(menu, win):
    import omni.kit.ui_test as ui_test
    await ui_test.menu_click(menu)
    await frames(30)
    f = labeled(win)
    log(f"dialog {win}: {list(f)}")
    return f


async def ok(win, label="OK"):
    import omni.kit.ui_test as ui_test
    for b in ui_test.find_all(f"{win}//Frame/**/Button[*]"):
        if b.widget.text.strip() == label:
            await b.click()
            await frames(30)
            return
    raise RuntimeError(f"no {label} button in {win}")


def prims_of(stage, type_name):
    return [str(p.GetPath()) for p in stage.Traverse() if p.GetTypeName() == type_name]


async def main():
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics
    import omni.kit.ui_test as ui_test
    import omni.graph.core as og
    results = {}
    try:
        for e in ("isaacsim.test.utils", "omni.kit.ui_test", "omni.kit.renderer.capture", "isaacsim.ros2.urdf"):
            enable_extension(e)
        await frames(300)

        # ---------------------------------------------------------------- 1. import from the ROS 2 node
        await ui_test.menu_click("File/Import from ROS2 URDF Node")
        await frames(60)
        W = "Import from ROS2 URDF Node"
        Q = lambda q: f"{W}//Frame/**/{q}"  # noqa: E731
        ui_test.find(Q("StringField[*].identifier=='ros2_urdf_node_name'")).model.set_value("robot_state_publisher")
        ui_test.find(Q("Button[*].identifier=='ros2_urdf_find_node'")).widget.call_clicked_fn()
        await frames(60)
        ui_test.find(Q("StringField[*].identifier=='ros2_urdf_output_path'")).model.set_value(ROBOT_OUT)
        ui_test.find(Q("ComboBox[*].identifier=='ros2_urdf_base_type'")).model.get_item_value_model().set_value(2)  # Mobile
        await frames(10)
        await shot("01_import_dialog")
        imp = ui_test.find(Q("Button[*].identifier=='ros2_urdf_import'"))
        for _ in range(300):
            if imp.widget.enabled:
                break
            await frames(1)
        imp.widget.call_clicked_fn()
        await frames(400)
        import omni.ui as ui
        w = ui.Workspace.get_window(W)
        if w:
            w.visible = False
        st = omni.usd.get_context().get_stage()
        results["imported"] = st.GetRootLayer().identifier
        # Property panel of /jackal > Variants > Physics: physx. The importer only switches it for this session;
        # choosing it in the panel writes it into the file, so the robot has physics wherever it is referenced.
        st.GetPrimAtPath(R).GetVariantSets().GetVariantSet("Physics").SetVariantSelection("physx")
        log("variant", st.GetPrimAtPath(R).GetVariantSets().GetVariantSelection("Physics"))
        log("stage", results["imported"])
        joints = [p for p in st.Traverse() if p.IsA(UsdPhysics.RevoluteJoint)]
        art = next(p for p in st.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI))
        base = st.GetPrimAtPath(f"{R}/Geometry/base_link")          # URDF root link: an Xform that physics never moves
        body = art                                                   # chassis_link: the rigid body, identity offset to base_link
        log("articulation root", art.GetPath(), "joints", [j.GetName() for j in joints])
        for j in joints:
            d = UsdPhysics.DriveAPI(j, "angular")
            log("  drive", j.GetName(), d.GetStiffnessAttr().Get(), d.GetDampingAttr().Get(), d.GetMaxForceAttr().Get())
        omni.usd.get_context().get_selection().set_selected_prim_paths([R], True)
        await frames(20)
        await shot("02b_physics_variant")
        from omni.kit.viewport.utility import frame_viewport_selection, get_active_viewport
        frame_viewport_selection(get_active_viewport())
        await frames(30)
        await shot("02_imported")

        # ---------------------------------------------------------------- 2. wheel drives: velocity control
        for j in joints:
            d = UsdPhysics.DriveAPI(j, "angular")
            omni.kit.commands.execute("ChangePropertyCommand", prop_path=d.GetStiffnessAttr().GetPath(), value=0.0, prev=None)
            omni.kit.commands.execute("ChangePropertyCommand", prop_path=d.GetDampingAttr().GetPath(), value=10000.0, prev=None)
            omni.kit.commands.execute("ChangePropertyCommand", prop_path=d.GetMaxForceAttr().GetPath(), value=40.0, prev=None)
        omni.usd.get_context().get_selection().set_selected_prim_paths([str(joints[0].GetPath())], True)
        await frames(30)
        await shot("03_wheel_drive")

        # ---------------------------------------------------------------- 3. sensors on chassis_link, frame name base_link
        omni.kit.commands.execute("CreateUsdAttributeCommand", prim=body, attr_name="isaac:nameOverride",
                                  attr_type=Sdf.ValueTypeNames.String, attr_value="base_link")
        log("nameOverride", body.GetAttribute("isaac:nameOverride").Get(), body.GetAppliedSchemas())
        bbc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"], useExtentsHint=False)
        rng = bbc.ComputeWorldBound(st.GetPrimAtPath(f"{R}/Geometry")).ComputeAlignedRange()
        top, front = float(rng.GetMax()[2]), float(rng.GetMax()[0])
        log("robot bbox", rng)
        before = set(prims_of(st, "Camera"))
        omni.usd.get_context().get_selection().set_selected_prim_paths([str(body.GetPath())], True)
        await ui_test.menu_click("Create/Camera")
        await frames(20)
        cam_new = [p for p in prims_of(st, "Camera") if p not in before]
        log("camera created", cam_new)
        cam = f"{body.GetPath()}/front_camera"
        if cam_new[0] != cam:
            omni.kit.commands.execute("MovePrim", path_from=cam_new[0], path_to=cam)
        cxf = UsdGeom.Xformable(st.GetPrimAtPath(cam))
        cam_xyz = (round(front - 0.03, 3), 0.0, round(top + 0.03, 3))
        cxf.ClearXformOpOrder()
        cxf.AddTranslateOp().Set(Gf.Vec3d(*cam_xyz))
        cxf.AddRotateXYZOp().Set(Gf.Vec3f(90, 0, -90))      # USD cameras look down -Z: this makes it look along +X
        UsdGeom.Camera(st.GetPrimAtPath(cam)).GetFocalLengthAttr().Set(14.0)
        UsdGeom.Camera(st.GetPrimAtPath(cam)).GetClippingRangeAttr().Set(Gf.Vec2f(0.05, 200.0))
        before = set(prims_of(st, "OmniLidar"))
        omni.usd.get_context().get_selection().set_selected_prim_paths([str(body.GetPath())], True)
        await ui_test.menu_click("Create/Sensors/RTX Lidar/Ouster/OS1")
        await frames(60)
        lid_new = [p for p in prims_of(st, "OmniLidar") if p not in before]
        log("lidar created", lid_new, [str(p.GetPath()) for p in st.Traverse() if "OS1" in p.GetName()][:5])
        lid_prim = st.GetPrimAtPath(lid_new[0])
        holder = lid_prim
        while "OS1" in holder.GetParent().GetName():
            holder = holder.GetParent()
        lid = f"{body.GetPath()}/lidar"
        omni.kit.commands.execute("MovePrim", path_from=str(holder.GetPath()), path_to=lid)
        lxf = UsdGeom.Xformable(st.GetPrimAtPath(lid))
        lid_xyz = (0.0, 0.0, round(top + 0.07, 3))
        ops = {op.GetOpName(): op for op in lxf.GetOrderedXformOps()}
        if "xformOp:translate" in ops:
            ops["xformOp:translate"].Set(Gf.Vec3d(*lid_xyz))
        else:
            lxf.ClearXformOpOrder()
            lxf.AddTranslateOp().Set(Gf.Vec3d(*lid_xyz))
        lidar_omni = [p for p in prims_of(st, "OmniLidar") if p.startswith(lid)][0]
        results.update(camera=cam, camera_xyz=cam_xyz, lidar=lidar_omni, lidar_xyz=lid_xyz)
        log("sensors", cam, cam_xyz, lidar_omni, lid_xyz)
        omni.usd.get_context().get_selection().set_selected_prim_paths([lid], True)
        await frames(30)
        await shot("04_sensors")

        # ---------------------------------------------------------------- 4. ROS 2 graphs from the menus
        f = await dialog("Tools/Robotics/ROS 2 OmniGraphs/Camera", "ROS2 Camera Graph")
        setf(f, "Graph Path", f"{G}/camera")
        setf(f, "Camera Prim", cam)
        setf(f, "Frame ID", "front_camera")
        setf(f, "Node Namespace", "camera")
        setf(f, "RGB Topic", "rgb")
        setf(f, "Depth Topic", "depth")
        setf(f, "Depth", True)             # RGB is on by default; add depth
        await shot("05_camera_graph")
        await ok("ROS2 Camera Graph")

        f = await dialog("Tools/Robotics/ROS 2 OmniGraphs/RTX Lidar", "ROS2 RTX Lidar Graph")
        setf(f, "Graph Path", f"{G}/lidar")
        setf(f, "Lidar Prim", lidar_omni)
        setf(f, "Frame ID", "lidar")
        setf(f, "Node Namespace", "lidar")
        setf(f, "Point Cloud Topic", "points")
        setf(f, "Laser Scan", False)       # a 3D LiDAR: publish the point cloud only
        setf(f, "Point Cloud", True)
        await frames(5)
        await shot("06_lidar_graph")
        await ok("ROS2 RTX Lidar Graph")

        f = await dialog("Tools/Robotics/ROS 2 OmniGraphs/Odometry Publisher", "ROS2 Odometry Graph")
        setf(f, "Graph Path", f"{G}/odometry")
        setf(f, "Robot Articulation Root", str(art.GetPath()))
        setf(f, "Chassis Link Prim", str(base.GetPath()))        # its name becomes the odom child frame: base_link
        await shot("07_odometry_graph")
        await ok("ROS2 Odometry Graph")
        # the robot TF tree must hang off the moving body, and include the sensors
        tfr = f"{G}/odometry/ComputeTFRobot"
        st.GetPrimAtPath(tfr).GetRelationship("inputs:parentPrim").SetTargets([body.GetPath()])
        wheels = [body.GetPath().AppendChild(n) for n in ("front_left_wheel_link", "front_right_wheel_link",
                                                          "rear_left_wheel_link", "rear_right_wheel_link")]
        # targets: the wheels and the two sensors (not chassis_link itself: it *is* the parent frame)
        st.GetPrimAtPath(tfr).GetRelationship("inputs:targetPrims").SetTargets(wheels + [Sdf.Path(cam), Sdf.Path(lid)])
        log("TF tree", st.GetPrimAtPath(tfr).GetRelationship("inputs:parentPrim").GetTargets(),
            st.GetPrimAtPath(tfr).GetRelationship("inputs:targetPrims").GetTargets())
        omni.usd.get_context().get_selection().set_selected_prim_paths([tfr], True)
        await frames(20)
        await shot("07b_tf_tree_node")

        f = await dialog("Tools/Robotics/ROS 2 OmniGraphs/Joint States", "ROS2 Joint States Graph")
        setf(f, "Graph Path", f"{G}/joint_states")
        setf(f, "Articulation Root", str(art.GetPath()))
        setf(f, "Publisher", True)           # off by default
        setf(f, "Publisher Topic", "joint_states")
        await shot("07c_joint_states")
        await ok("ROS2 Joint States Graph")

        f = await dialog("Tools/Robotics/OmniGraph Controllers/Differential Controller", "Differential Controller")
        setf(f, "graph path", f"{G}/drive")
        setf(f, "Robot Prim", str(art.GetPath()))
        setf(f, "wheel radius", 0.098)
        setf(f, "distance between wheels", 0.37559)
        setf(f, "Left Joint Name", "front_left_wheel_joint")
        setf(f, "Right Joint Name", "front_right_wheel_joint")
        await shot("08_diff_controller")
        await ok("Differential Controller")

        # ---------------------------------------------------------------- 5. Action Graph edits: cmd_vel + rear wheels
        drive = f"{G}/drive"
        nodes = {n.get_prim_path().split("/")[-1]: n.get_type_name() for n in og.get_graph_by_path(drive).get_nodes()}
        log("drive graph nodes", nodes)
        keys = og.Controller.Keys
        og.Controller.edit(drive, {
            keys.CREATE_NODES: [
                ("SubscribeTwist", "isaacsim.ros2.bridge.ROS2SubscribeTwist"),
                ("BreakLinear", "omni.graph.nodes.BreakVector3"),
                ("BreakAngular", "omni.graph.nodes.BreakVector3"),
                ("ArticulationControllerRear", "isaacsim.core.nodes.IsaacArticulationController"),
                ("ArrayNamesRear", "omni.graph.nodes.ConstructArray"),
            ],
            keys.CREATE_ATTRIBUTES: [("ArrayNamesRear.inputs:input1", "token")],
            keys.SET_VALUES: [
                ("SubscribeTwist.inputs:topicName", "cmd_vel"),
                ("ArrayNamesRear.inputs:arrayType", "token[]"),
                ("ArrayNamesRear.inputs:arraySize", 2),
                ("ArrayNamesRear.inputs:input0", "rear_left_wheel_joint"),
                ("ArrayNamesRear.inputs:input1", "rear_right_wheel_joint"),
                ("ArticulationControllerRear.inputs:targetPrim", str(art.GetPath())),
            ],
            keys.CONNECT: [
                (f"{drive}/OnPlaybackTick.outputs:tick", f"{drive}/SubscribeTwist.inputs:execIn"),
                (f"{drive}/SubscribeTwist.outputs:linearVelocity", f"{drive}/BreakLinear.inputs:tuple"),
                (f"{drive}/SubscribeTwist.outputs:angularVelocity", f"{drive}/BreakAngular.inputs:tuple"),
                (f"{drive}/BreakLinear.outputs:x", f"{drive}/DifferentialController.inputs:linearVelocity"),
                (f"{drive}/BreakAngular.outputs:z", f"{drive}/DifferentialController.inputs:angularVelocity"),
                (f"{drive}/OnPlaybackTick.outputs:tick", f"{drive}/ArticulationControllerRear.inputs:execIn"),
                (f"{drive}/DifferentialController.outputs:velocityCommand", f"{drive}/ArticulationControllerRear.inputs:velocityCommand"),
                (f"{drive}/ArrayNamesRear.outputs:array", f"{drive}/ArticulationControllerRear.inputs:jointNames"),
            ],
        })
        await frames(10)
        try:
            from omni.graph.window.action.action_graph_extension import ActionGraphExtension
            ActionGraphExtension.show_graph([st.GetPrimAtPath(drive)])
            await frames(60)
            aw = ui.Workspace.get_window(ActionGraphExtension.WINDOW_NAME)
            vw = ui.Workspace.get_window("Viewport")
            if aw and vw:
                aw.dock_in(vw, ui.DockPosition.SAME)
                await frames(30)
                aw.focus()
            await frames(60)
            await shot("09_drive_graph")
            if vw:
                vw.focus()
        except Exception:
            log("graph window:", traceback.format_exc())

        # ---------------------------------------------------------------- 6. save
        graphs = {str(p.GetPath()): sorted({c.GetAttribute("node:type").Get() for c in p.GetChildren()
                                           if c.GetAttribute("node:type")}) for p in st.Traverse() if p.GetTypeName() == "OmniGraph"}
        results["graphs"] = graphs
        out = os.path.join(os.path.dirname(results["imported"]), "jackal_ros.usda")
        omni.usd.get_context().save_as_stage(out)
        await frames(60)
        results["saved"] = out
        omni.usd.get_context().get_selection().set_selected_prim_paths([], True)
        ui.Workspace.show_window("Stage")
        await shot("10_saved")
        log("RESULTS " + json.dumps(results))
    except Exception:
        log(traceback.format_exc())
    log("DONE")
    if not os.environ.get("KEEP_OPEN"):
        app.post_quit()
        await frames(30)
        os._exit(0)


asyncio.ensure_future(main())
