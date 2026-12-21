"""Fixed-base DEUX tray pickup."""
from dataclasses import replace
import json
import os
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation
import robosimstudio as rss
from robosimstudio.core.render.spec import RenderSpec
from robosimstudio.core.render.finish import Finish

ROOT = Path(__file__).resolve().parent
ASSETS = ROOT / "assets"
SHARED = ROOT.parent
SHARED_ASSETS = SHARED / "assets"
sys.path.insert(0, str(ROOT))
from deux_robot import register_deux
from assets.bakery_box import WIDTH as BOX_WIDTH, add_bakery_box

physics = replace(rss.MUJOCO_500HZ, use_cuda_graph=False).with_backend(
    "*", rss.backend("mujoco", use_mujoco_cpu=True, enable_multiccd=True))
from robosimstudio.core.render.scenery import register_scenery

@register_scenery("cf_pickup_recess")
def recess_light(kit):
    from pxr import Gf, UsdGeom, UsdLux
    lamp = UsdLux.SphereLight.Define(kit.stage,"/root/PickupLight")
    lamp.CreateRadiusAttr(.20)
    lamp.CreateIntensityAttr(65000.)
    UsdGeom.Xformable(lamp).AddTranslateOp().Set(Gf.Vec3d(*station(-1.15,-.55,2.15)))

scene = rss.Scene(cell="void", name="DEUX tray pickup", render=RenderSpec(environment="lab", scenery="cf_pickup_recess"), physics=physics)
from robosimstudio.robots import get_embodiment, get_gripper, register_gripper
robot = get_embodiment(register_deux(source_drives=True))
from layout import X, Y, Z, WIDTH, DEPTH, RIM, FLOOR, NEAR, arrange
from xml.etree import ElementTree as ET
import newton

def configure(builder, shapes):
    original_appearance(builder, shapes)
    lift_joint = builder.joint_label.index("deux/lift_joint")
    dof = builder.joint_qd_start[lift_joint]
    if packing_demo:
        builder.joint_q[builder.joint_q_start[lift_joint]] = -.075
        builder.joint_target_q[dof] = -.075
    builder.joint_target_mode[dof] = int(newton.JointTargetMode.POSITION)
    builder.joint_target_ke[dof] = 30000.
    builder.joint_target_kd[dof] = 18000.
    if packing_demo and len(positions) > 2:
        # Approximate the right gripper's rubber pads in the simulation.
        fingertips = ("thumb_3", "index_2", "third_2")
        for i, body in enumerate(builder.shape_body):
            if body >= 0 and builder.body_label[body] in {f"deux/right_hand_{tip}" for tip in fingertips}:
                builder.shape_material_mu[i] = 1.85

original_appearance = robot.appearance
tree = ET.parse(robot.asset.path)
reference = SHARED_ASSETS / "zed"
camera = ET.parse(reference / "urdf/deux_fixed_zed2i.urdf").getroot()
for element in camera:
    if element.tag in ("joint", "link") and element.get("name", "").startswith("zed_"):
        for mesh in element.iter("mesh"):
            mesh.set("filename", str(reference / "meshes/zed2i.stl"))
        tree.getroot().append(element)
destination = ROOT / "run/fixed_deux.urdf"
destination.parent.mkdir(exist_ok=True)
tree.write(destination)
robot = replace(robot, asset=replace(robot.asset, path=str(destination)), appearance=configure)
zed_focal = 320 / np.tan(np.deg2rad(50))
# Offset the rendered eye past the front of the imported housing mesh.
scene.add(rss.CameraSpec(name="zed2i_left", parent_frame="zed_left_camera_frame_optical",
                         xform=(0,0,.025,0,0,0,1), width=640,height=480,near=.06,fx=zed_focal,fy=zed_focal))
right = robot.arms[1]
hand_spec = get_gripper(right.gripper)
grasp = replace(hand_spec, name="cf_pickup_right",
                finger_closed_q=(0.,-1.327,.315,.819,1.543,-1.530,-.122))
register_gripper(grasp)
# tower_32 wood opening spans Y 0.99..3.12 m at X -6.03 in the exported meshes.
# Keep the wall fixtures in the opening and place the handling station at the projecting edge.
projection = .56
origin = np.array([6.03-.41-projection, -8-(.99+3.12)/2, .09])
def station(x,y,z):
    return tuple(origin+[x,y,z])

packing_demo = os.getenv("TRAY_MODE", "packing") == "packing"
positions = arrange(os.getenv("TRAY_SEED"), packing=packing_demo)
pick_reference = (X + NEAR, Y - .18, Z + FLOOR + .001)
target = next(iter(positions))
mochi = target.startswith("mochi")
base = (X + NEAR - .620, Y, origin[2])
left = replace(robot.arms[0], home_q=(.55, -.5, 0., 1.94, 0., 0., 0.))
right = replace(right, gripper=grasp.name, home_q=(-.55, .5, 0., -1.94, 0., 0., 0.))
scene.add(rss.robot(replace(robot, arms=(left, right)), at=base))
for filename, color in json.loads((SHARED_ASSETS / "tower.json").read_text()).items():
    scene.add(rss.StaticSpec(name=Path(filename).stem, asset=rss.AssetSpec(path=str(SHARED_ASSETS/filename)),
                             xform=(0,-8,.09,0,0,1,0), collide=False, color=tuple(color),
                             finish=Finish(texture=str(SHARED_ASSETS/"wood_veneer.jpg")) if filename=="tower_32.obj" else None))
height = 1.02
cafe = SHARED / "original_view" / "cafe"
for rgb in json.loads((cafe / "palette.json").read_text()):
    scene.add(rss.StaticSpec(name="cafe_"+rgb, asset=rss.AssetSpec(path=str(cafe/(rgb+".obj"))),
                             xform=(*station(projection,0,0),0,0,0,1), collide=False,
                             finish=Finish(roughness=.12, metallic=.45) if rgb=="365465" else None,
                             color=tuple(int(rgb[i:i+2],16)/255 for i in (0,2,4))))
# The flush glass supports both targets. Leave the channel open to its real depth.
for name, x0, x1, half_y, top in (
    ("pickup_counter",-.07,.235,1.05,height),("pickup_back",.365,1.23,1.05,height),
    ("channel_floor",.235,.365,.90,.93),
):
    scene.add(rss.slab(name=name,at=station((x0+x1)/2+projection,0,top/2),
                       half=((x1-x0)/2,half_y,top/2),visible=False))
for side in (-1,1):
    scene.add(rss.slab(name=f"channel_end_{side}",at=station(.30+projection,side*.975,height/2),
                       half=(.065,.075,height/2),visible=False))
for side, name in ((-1,"right"), (1,"left")):
    scene.add(rss.slab(name=f"pickup_counter_{name}", at=station(.165+projection,side*1.26,height/2),
                       half=(.235,.21,height/2), visible=False))
# Top and underside measured on tower_32, transformed by the tower's world pose.
table_xy = np.array([2.6781,-8.0252])
table_top = .83
scene.add(rss.slab(name="cafe_table",at=(*table_xy,table_top-.02),half=(1.25,.475,.02),visible=False))
d, w, r = DEPTH/2, WIDTH/2, RIM/2
for name, x, y, z, hx, hy, hz in [
    ("floor", 0, 0, FLOOR/2, d, w, FLOOR/2),
    ("left", 0, w-r, FLOOR+.004, d, r, .004),
    ("right", 0, r-w, FLOOR+.004, d, r, .004),
    ("end", d-r, 0, FLOOR+.004, r, w-RIM, .004),
    ("front", r-d, 0, FLOOR+.004, r, w-RIM, .004),
]:
    scene.add(rss.slab(name="tray_"+name, at=(X+x,Y+y,Z+z), half=(hx,hy,hz), color=(.50,.33,.18)))

box_origin = (X, Y-(WIDTH+BOX_WIDTH)/2-.022, Z)
add_bakery_box(scene, box_origin)

flavors = ("blueberry", "tangerine", "caramel", "choco_banana")
for name, pos in positions.items():
    bread = name.startswith("bread")
    folder = SHARED_ASSETS / "breadbag_model_v6" if bread else ASSETS / "chapssaltteok_update"
    mesh = "opaque_envelope.obj" if bread else f"{flavors[int(name[-1])-1]}_update.obj"
    texture = "breadbag_albedo.png" if bread else "wrappers.png"
    asset = rss.AssetSpec(path=str(folder/mesh), texture=str(folder/texture),
                          collision_paths=tuple(map(str, sorted(folder.glob("collision_*.obj")))))
    scene.add(rss.body(name=name, at=pos, quat=tuple(Rotation.from_euler("z",-90,degrees=True).as_quat()),
                       asset=asset, mass=.08, friction=1.45 if packing_demo and bread else .8))
scene.add(rss.CameraSpec(name="tray", eye=(X-.32,Y,1.99), look_at=(X,Y,1.16),
                         up=(1,0,0), width=1100, height=700, fov_y=37))
scene.add(rss.CameraSpec(name="packing", eye=(X-.68,Y-.34,2.37), look_at=(X,Y-.23,1.20),
                         up=(0,0,1), width=1440, height=900, fov_y=46))
scene.add(rss.CameraSpec(name="box_detail", eye=(X-.64,box_origin[1]-.24,1.53),
                         look_at=(X,box_origin[1],1.27), up=(0,0,1),
                         width=1200, height=900, fov_y=45))
kinds = positions
def hand_contacts(sim):
    solver = sim.pipeline.solver
    result = {"left": set(), "right": set()}
    for contact in solver.mj_data.contact:
        if contact.dist > 0:
            continue
        a,b = [solver.mj_model.body(int(solver.mj_model.geom_bodyid[i])).name for i in contact.geom]
        for item, link in ((a,b),(b,a)):
            for side in result:
                if item in kinds and link.startswith(f"deux_{side}_hand_"):
                    result[side].add(item)
    return {side:sorted(items) for side,items in result.items()}

from camera_models import left_grasp_rectified_spec, right_grasp_rectified_spec
for side, calibrate in (("left", left_grasp_rectified_spec), ("right", right_grasp_rectified_spec)):
    scene.add(calibrate(rss.CameraSpec(name=f"{side}_wrist_rgb", width=640, height=480,
        parent_frame=f"{side}_hand_cam_0_pose", near=.001)))

from functools import partial
from pickup import lift
from packing import pack

routines = {"오른손으로 집기": partial(lift, target=target, contacts=hand_contacts)}
if packing_demo:
    routines = {"오른손으로 빵·떡 담기": partial(
        pack, targets=tuple(positions), references={
            "bread": pick_reference,
            "mochi": (pick_reference[0]-.003, *pick_reference[1:]),
        }, box_origin=box_origin, contacts=hand_contacts,
    )}


def refresh_live_panel(session):
    widgets = session.host_widgets
    if "shuffle" not in widgets:
        with session.host_folder:
            label = "찹쌀떡" if mochi else "소금빵"
            session.server.gui.add_markdown(
                f"포장 시연 · 소금빵 {sum(n.startswith('bread') for n in positions)}개 · 찹쌀떡 {sum(n.startswith('mochi') for n in positions)}개" if packing_demo
                else f"로봇 기준 앞줄 오른쪽 · **{label}**"
            )
            mode = session.server.gui.add_button("무작위 진열로 전환" if packing_demo else "포장 시연으로 전환")
            @mode.on_click
            def switch(event):
                widgets["pending_mode"] = "random" if packing_demo else "packing"
            widgets["shuffle"] = session.server.gui.add_button("무작위 재배치")

        @widgets["shuffle"].on_click
        def shuffle(event):
            widgets["pending_mode"] = "packing" if packing_demo else "random"
            widgets["reseed"] = True

        if session.live is not None:
            session.live.show_frustums = False
            session.live._frustums.value = False
        session.aim_camera((X-.68,Y-.34,2.37), (X,Y-.23,1.20))
    if not session.host.script and (pending := widgets.pop("pending_mode", None)):
        os.environ["TRAY_MODE"] = pending
        if widgets.pop("reseed", False):
            os.environ.pop("TRAY_SEED", None)
        session.host.cmd_reload()
