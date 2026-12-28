"""DEUX cafe pick and place."""
from dataclasses import replace
import json
import os
from pathlib import Path
import sys

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
from robosimstudio_studio.routine import hand
import robosimstudio as rss
from robosimstudio.core.render.spec import RenderSpec
from robosimstudio.core.render.finish import Finish
from robosimstudio_studio.routine import grip, reach, wait

ROOT = Path(__file__).resolve().parent
ASSETS = ROOT / "assets"
sys.path.insert(0, str(ROOT))
from deux_robot import register_deux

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

scene = rss.Scene(cell="void", name="CF tower customer pickup", render=RenderSpec(environment="lab", scenery="cf_pickup_recess"), physics=physics)
from robosimstudio.robots import get_embodiment, get_gripper, register_gripper
robot = get_embodiment(register_deux(source_drives=True))
sys.path.insert(0,str(ROOT))
import mobile_base, importlib
importlib.reload(mobile_base)
from mobile_base import mobile_robot
(ROOT/"run").mkdir(exist_ok=True)
order = json.loads((ROOT/os.environ.get("DEUX_ORDER_FILE", "order.json")).read_text())
if "DEUX_ORDER_SEED" in os.environ:
    from cafe_order import sample_order
    order = sample_order(order, int(os.environ["DEUX_ORDER_SEED"]))
display_template = json.loads((ROOT/"order-cans-4x3-pizzas-1x4.json").read_text())
# Fill the left shelf in contiguous product groups, three items per row.
display_columns = (5.54, 5.66, 5.78)
pizza_example = next(i for i in display_template["items"] if i["kind"] == "gopizza")
pizza_slots = []
for row in range(6):
    y = -8.70 - .22 * row
    for x in display_columns:
        index = len(pizza_slots) + 1
        pizza_slots.append({**pizza_example, "id": "gopizza" if index == 1 else f"gopizza_{index}",
                            "pose": [x, y, *pizza_example["pose"][2:]]})
pizza_slots = pizza_slots[:16]
can_slots = [i for i in display_template["items"] if i["kind"] == "cola"]
# Episode IDs encode column then row. Fill a row before opening the next.
can_slots.sort(key=lambda item: tuple(reversed(item["id"].split("_")[1:])))
mochi_flavors = {
    "mochi_blueberry": "블루베리 크림치즈",
    "mochi_tangerine": "귤 앙금",
    "mochi_caramel": "카라멜 우유크림",
    "mochi_choco_banana": "초코 바나나",
}
display_limits = {"gopizza": len(pizza_slots), "cola": len(can_slots), "breadbag": len(display_columns)}
default_order = "DEUX_ORDER_FILE" not in os.environ and "DEUX_ORDER_SEED" not in os.environ
display_counts = {**order["counts"], "breadbag": 1} if default_order else None
if "DEUX_DISPLAY_COUNTS" in os.environ:
    display_counts = json.loads(os.environ["DEUX_DISPLAY_COUNTS"])
if display_counts is not None:
    stock = pizza_slots[:display_counts.get("gopizza", 0)]
    pizza_rows = (len(stock) + 2) // 3
    cans = can_slots[:display_counts.get("cola", 0)]
    for i, item in enumerate(cans):
        # Match the nominal 18 cm lateral spacing of the GR00T can shelf.
        y = -8.70 - .22 * pizza_rows - .18 * (i // 3)
        name = "cola" if i == 0 else f"cola_{i + 1}"
        stock.append({**item, "id": name, "pose": [display_columns[i % 3], y, *item["pose"][2:]]})
    # Keep the tall bag clear of the idle hand during pizza and cola pickups.
    next_row = -8.70 - .22 * pizza_rows - .18 * ((len(cans) + 2) // 3)
    bag_y = min(-9.62, next_row - .10)
    shelf_quat = Rotation.from_euler("z", -90, degrees=True).as_quat().tolist()
    for i, x in enumerate(display_columns[:display_counts.get("breadbag", 0)]):
        name = "breadbag" if i == 0 else f"breadbag_{i + 1}"
        stock.append({"id": name, "kind": "breadbag",
                      "pose": [x, bag_y, 1.111, *shelf_quat]})
    # Keep the 158 mm wrappers clear of the neighbouring stock, including their twists.
    mochi_y = bag_y - .17 if display_counts.get("breadbag") and next_row - bag_y < .16 else next_row
    # Keep the first two selected wrappers within reach even when earlier flavours are off.
    mochi_y = min(-9.10, mochi_y)
    for i, kind in enumerate(k for k in mochi_flavors if display_counts.get(k)):
        stock.append({"id": kind, "kind": kind, "pose": [5.54 + .10*i, mochi_y, 1.111, *shelf_quat]})
    order = {**order, "items": stock,
             "counts": {k: min(order["counts"].get(k, 0), n) for k, n in display_counts.items() if k in ("cola", "gopizza")}}

robot = mobile_robot(robot, ROOT/"run"/"mobile_deux.urdf", start_x=order.get("start_base_x", -.12))
zed_focal = 320 / np.tan(np.deg2rad(50))
scene.add(rss.CameraSpec(name="zed2i_left", parent_frame="zed_left_camera_frame_optical",
                         xform=(0,0,0,0,0,0,1), width=640,height=480,near=.06,fx=zed_focal,fy=zed_focal))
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

# The mirrored elbow axes flex forward with opposite signs.
arms = [
    replace(arm, home_q=(0., 0., 0., elbow, 0., 0., 0.),
            home_gripper_q=(0.,) * len(get_gripper(arm.gripper).finger_names))
    for arm, elbow in ((robot.arms[0], np.pi / 2), (replace(right, gripper=grasp.name), -np.pi / 2))
]
scene.add(rss.robot(replace(robot, arms=tuple(arms)), at=tuple(origin)))
for filename, color in json.loads((ASSETS / "tower.json").read_text()).items():
    scene.add(rss.StaticSpec(name=Path(filename).stem, asset=rss.AssetSpec(path=str(ASSETS/filename)),
                             xform=(0,-8,.09,0,0,1,0), collide=False, color=tuple(color),
                             finish=Finish(texture=str(ASSETS/"wood_veneer.jpg")) if filename=="tower_32.obj" else None))
height = 1.02
cafe = ROOT / "original_view" / "cafe"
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
from cafe_navigation import PlanarCostmap, configure, furniture
dock_yaw=np.deg2rad(120)
route, obstacle_bounds=configure(scene,origin,(4.12,-8.93))

# Only the 35 mm top projects into the customer aisle.
scene.add(rss.slab(name="counter_front_lip",at=station(projection-.11,0,height-.0175),
                   half=(.04,1.47,.0175),visible=False))
tray=order.get("tray")
if tray:
    tray_center=np.array(tray[:2])
    tray_rotation=Rotation.from_euler("z",tray[2],degrees=True)
    for name,x,y,z,hx,hy,hz in [
        ("tray_floor",0,0,.002,.15,.10,.002),
        ("tray_left",0,.0985,.008,.15,.0015,.004),
        ("tray_right",0,-.0985,.008,.15,.0015,.004),
        ("tray_end",.1485,0,.008,.0015,.097,.004),
        ("tray_front",-.1485,0,.008,.0015,.097,.004),
    ]:
        pos=np.r_[tray_center,table_top]+tray_rotation.apply([x,y,z])
        scene.add(rss.slab(name=name,at=(*pos,*tray_rotation.as_quat()),half=(hx,hy,hz),
                           color=(.50,.33,.18)))
kinds = {item["id"]: item["kind"] for item in order["items"]}
for item in order["items"]:
    if item["kind"] == "cola":
        can = ASSETS / "coca_cola_355ml"
        scene.add(rss.body(name=item["id"], at=tuple(item["pose"][:3]), quat=tuple(item["pose"][3:]),
                           asset=rss.AssetSpec(path=str(can/"coca_cola.obj"), texture=str(can/"material_0.png")),
                           mass=.37, friction=.8))
        continue
    if item["kind"] in ("gopizza", "breadbag") or item["kind"] in mochi_flavors:
        if item["kind"] in mochi_flavors:
            package = ASSETS / "chapssaltteok"
            mesh, texture, mass = item["kind"].removeprefix("mochi_") + ".obj", "wrappers.png", .08
        elif item["kind"] == "breadbag":
            package = ASSETS / "breadbag_model_v6"
            mesh, texture, mass = "opaque_envelope.obj", "breadbag_albedo.png", .08
        else:
            package = ASSETS / "gopizza_cheese"
            mesh, texture, mass = "gopizza.obj", "material_0.png", .09
        scene.add(rss.body(name=item["id"], at=tuple(item["pose"][:3]), quat=tuple(item["pose"][3:]),
                           asset=rss.AssetSpec(path=str(package/mesh), texture=str(package/texture),
                                               collision_paths=tuple(map(str,sorted(package.glob("collision_*.obj"))))),
                           mass=mass, friction=.8))
        continue
    raise ValueError(item["kind"])
# The three-column display spans y=-10.56 to -8.70, north of the original layout.
shelf_center_y = -9.60 if display_counts is not None else -10.055
scene.add(rss.CameraSpec(name="shelf_overhead", eye=(5.68, shelf_center_y, 2.50),
                         look_at=(5.68, shelf_center_y, 1.11), up=(0, 1, 0),
                         width=1100, height=800, fov_y=82))
scene.add(rss.CameraSpec(name="shelf_oblique", eye=(5.15, shelf_center_y, 2.35),
                         look_at=(5.68, shelf_center_y, 1.11), up=(0, 1, 0),
                         width=1100, height=800, fov_y=82))
scene.add(rss.CameraSpec(name="pickup", eye=station(-2.30,-1.0,1.80), look_at=station(.88,.10,1.23),
                         up=(0,0,1), width=800,height=600,fov_y=58))

scene.add(rss.CameraSpec(name="counter_detail", eye=station(-1.05,2.22,1.74),look_at=station(.72,-.12,1.23),
                         up=(0,0,1),width=900,height=680,fov_y=60))
# Fixed free-view pose from the operator's café overview, with the same vertical FOV and aspect.
scene.add(rss.CameraSpec(name="cctv", eye=(2.804109, -5.574403, 3.467815),
                         look_at=(5.255125, -10.120180, .353769), up=(0, 0, 1),
                         width=922, height=960, fov_y=45))

def get_cctv():
    """Read one RGB frame from the fixed CCTV in the current live simulation."""
    camera = sim._camera_for("cctv")
    renderer = sim.make_renderer("tiled", cameras=[camera], channels=["rgb"])
    try:
        return np.ascontiguousarray(renderer.render(sim.state)["cctv"]["rgb"][:, :, :3]).copy()
    finally:
        renderer.close()

scene.add(rss.CameraSpec(name="cafe_delivery",eye=(1.3,-11.3,2.78),look_at=(2.75,-8.32,.91),
                         up=(0,0,1),width=900,height=680,fov_y=58))
scene.add(rss.CameraSpec(name="tower_overview", eye=(90,-110,75), look_at=(18,0,8),
                         up=(0,0,1), width=1000,height=700,fov_y=54,far=350.0))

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

def finger_forces(sim):
    """Total normal force on each finger [N], ordered thumb, index, third: an ideal, noise-free tactile sensor.

    Like a real one it cannot tell what is touching: an item, the table and another finger all count.
    """
    model, data = sim.pipeline.solver.mj_model, sim.pipeline.solver.mj_data
    result = {"left": [0.] * 3, "right": [0.] * 3}
    force = np.zeros(6)
    for i, contact in enumerate(data.contact):
        touching = {(side, k) for geom in contact.geom for side in result for k, finger in enumerate(("thumb", "index", "third"))
                    if model.body(int(model.geom_bodyid[geom])).name.startswith(f"deux_{side}_hand_{finger}_")}
        if touching:
            mujoco.mj_contactForce(model, data, i, force)
            for side, k in touching:
                result[side][k] += float(force[0])
    return result

from camera_models import left_grasp_rectified_spec, right_grasp_rectified_spec
for side, calibrate in (("left", left_grasp_rectified_spec), ("right", right_grasp_rectified_spec)):
    scene.add(calibrate(rss.CameraSpec(name=f"{side}_wrist_rgb", width=640, height=480,
        parent_frame=f"{side}_hand_cam_0_pose", near=.001)))

def restore_layout(folder, model, data):
    # Packaged layouts predate the trailing bread bag free joint.
    nq, nv = model.nq, model.nv
    if "breadbag" in kinds:
        joint = model.body("breadbag").jntadr[0]
        nq, nv = model.jnt_qposadr[joint], model.jnt_dofadr[joint]
    with np.load(folder / "replay.npz") as replay:
        data.qpos[:nq] = replay["qpos"][0]
        data.qvel[:nv] = replay["qvel"][0]


def revised_pick(folder):
    def play(sim,session):
        import mujoco
        solver=sim.pipeline.solver
        m,d=solver.mj_model,solver.mj_data
        meta=json.loads((folder/"meta.json").read_text())
        with np.load(folder/"steps.npz") as steps:
            actions=steps["action"]
        restore_layout(folder, m, d)
        d.qacc_warmstart[:]=0
        d.ctrl[:]=actions[0]
        mujoco.mj_forward(m,d)
        solver._update_newton_state(sim.model,sim.state,d,sim.state)
        dofs=sim.model.joint_qd_start.numpy()[[sim.model.joint_label.index("deux/"+n.removeprefix("deux_")) for n in meta["joint_names"]]]
        interval=solver.update_data_interval
        panels=list(session.arms.values())
        suspended=[p.suspended for p in panels]
        try:
            solver.update_data_interval=0
            for p in panels:p.suspended=True
            ctrl=sim.pipeline.control.joint_target_q
            values=ctrl.numpy()
            for action in actions:
                values[dofs]=action
                ctrl.assign(values)
                yield
            name=meta["target"]
            rise=d.body(name).xpos[2]-meta["initial_object_positions"][meta["object_names"].index(name)][2]
            if rise<.045 or name not in hand_contacts(sim)[meta["side"]]:
                raise RuntimeError(f"Live grip check failed for {name}: {rise:.3f} m")
        finally:
            solver.update_data_interval=interval
            for p,prior in zip(panels,suspended):
                p.aim(*hand(session,p.name),moving=False)
                p.suspended=prior
    return play

routines = {str(f.parent.relative_to(ROOT/"layouts")): revised_pick(f.parent)
            for f in sorted((ROOT/"layouts").glob("*/*/meta.json")) if default_order and "DEUX_DISPLAY_COUNTS" not in os.environ}

import package_tools, pick_tools, place_tools
from ros2.tool_catalog import TOOLS as routine_tools, bind_tools
object_labels = {"cola": "콜라", "gopizza": "고피자", "breadbag": "빵 봉투",
                 **{kind: label + " 찹쌀떡" for kind, label in mochi_flavors.items()}}
routine_objects = {kind: object_labels.get(kind, kind) for kind in kinds.values()}
demo_y_offsets = {i["id"]: i["demo_y_offset"] for i in order["items"] if "demo_y_offset" in i}
# The bundled delivery order uses the original pizza and can slots.
delivery_kinds = {name: kind for name, kind in kinds.items() if kind in ("gopizza", "cola")}
from delivery import deliver_order
from functools import partial
costmap = PlanarCostmap(obstacle_bounds)
delivery_context = dict(kinds=delivery_kinds, counts=order["counts"], shelf_center_y=shelf_center_y, origin=origin, height=height, costmap=costmap, table_dock=route[-1],
                        tray=tray, hand_contacts=hand_contacts)
package_context = dict(delivery_context, kinds=kinds, mochi_flavors=mochi_flavors)
routines.update(bind_tools(
    pick_tools.install(pick_tools.catalog(), origin, height, hand_contacts, delivery_kinds, demo_y_offsets,
                       shelf_center_y=shelf_center_y),
    place_tools.install(origin, route, tray, hand_contacts, delivery_kinds),
    package_tools.install(package_context)))
routines["deliver_order"] = partial(deliver_order, context=delivery_context)
routines["deliver_mochi"] = partial(package_tools.deliver_mochi, context=package_context)


def play_gui(live, name):
    # Use the same host modules as the ROS bridge, even when it isn't running.
    path = str(ROOT / "ros2")
    if path not in sys.path:
        sys.path.insert(0, path)
    from deux_sim_io import submit_gui
    return submit_gui(live, name)


def refresh_live_panel(session):
    """Refresh the revision panel, shelf settings and navigation costmap."""
    from PIL import Image, ImageDraw

    sim = session.host.sim
    widgets = session.host_widgets
    if "task_panel" not in widgets:
        from ros2.task_panel import TaskPanel
        with session.host_folder:
            widgets["task_panel"] = TaskPanel(session.server.gui, routine_tools)
    widgets["task_panel"].refresh(getattr(session.host, "remote_manager", None))
    if "apply_stock" not in widgets:
        gui = session.server.gui
        panel = gui.add_panel()
        with panel.add_tab("진열 설정"):
            selectors = {}
            for kind, label in (("gopizza", "고피자 (최대 3열)"), ("cola", "콜라 (최대 3열)"),
                                ("breadbag", "빵 봉투 (최대 3열)")):
                maximum = display_limits[kind]
                count = sum(value == kind for value in kinds.values())
                selectors[kind] = gui.add_slider(label, min=0, max=maximum, step=1, initial_value=min(maximum, count))
            for kind, label in mochi_flavors.items():
                selectors[kind] = gui.add_checkbox(label + " 찹쌀떡", initial_value=kind in kinds.values())
            apply = gui.add_button("선택 수량으로 다시 진열")
            widgets["apply_stock"] = apply
            @apply.on_click
            def request_stock(_event):
                widgets["pending_stock"] = {k: int(control.value) for k, control in selectors.items()}
            camera = sim._camera_for("shelf_overhead")
            renderer = sim.make_renderer("tiled", cameras=[camera], channels=["rgb"])
            try:
                frame = renderer.render(sim.state)[camera.name]["rgb"]
                gui.add_image(np.ascontiguousarray(frame[::2, ::2, :3]), label="초기 진열 · 선반 위에서 본 모습")
            finally:
                renderer.close()
        panel.float(x=12, y=12, width=250, height=510)
        view_y = -10.38
        if display_counts is not None:
            view_y = np.mean([item["pose"][1] for item in order["items"]]) if kinds else shelf_center_y
        session.aim_camera((4.72, view_y - .10, 2.12), (5.65, view_y, 1.11))
    pending = widgets.pop("pending_stock", None)
    if pending is not None:
        os.environ["DEUX_DISPLAY_COUNTS"] = json.dumps(pending)
        session.host.cmd_reload()
        return
    if "costmap_image" not in widgets:
        costs = costmap.costs[::-1]
        pixels = np.full((*costs.shape, 3), [235, 241, 238], dtype=np.uint8)
        pixels[costs > 1.] = [208, 185, 131]
        pixels[~np.isfinite(costs)] = [95, 107, 118]
        background = Image.fromarray(pixels)
        draw = ImageDraw.Draw(background)
        for obstacle in costmap.obstacles:
            draw.polygon([((x-costmap.x[0])/costmap.resolution, (costmap.y[-1]-y)/costmap.resolution)
                          for x, y in obstacle.exterior.coords], fill=(46, 55, 63))
        widgets["costmap_background"] = background
        names = ["deux/cafe_base_x", "deux/cafe_base_y", "deux/cafe_base_yaw"]
        widgets["costmap_indices"] = sim.model.joint_q_start.numpy()[[sim.model.joint_label.index(n) for n in names]]
        panel = session.server.gui.add_panel()
        with panel.add_tab("Costmap"):
            widgets["costmap_image"] = session.server.gui.add_image(np.asarray(background), format="png")
        panel.float(x=-12, y=-12, width=190, height=242)

    x, y, yaw = sim.state.joint_q.numpy()[widgets["costmap_indices"]]
    def pixel(x, y):
        return (round((x-costmap.x[0])/costmap.resolution), round((costmap.y[-1]-y)/costmap.resolution))

    center = pixel(origin[0]+x, origin[1]+y)
    route = tuple(pixel(*p[:2]) for p in costmap.active_route)
    state = center, round(float(yaw), 2), route
    if widgets.get("costmap_state") == state:
        return
    image = widgets["costmap_background"].copy()
    draw = ImageDraw.Draw(image)
    if route:
        if len(route) > 1:
            draw.line(route, fill="#00a6a0", width=3)
        gx, gy = route[-1]
        draw.ellipse((gx-3, gy-3, gx+3, gy+3), fill="#ffbd54", outline="#232b32")
    cx, cy = center
    arrow = [(cx + u*np.cos(yaw) - v*np.sin(yaw), cy - u*np.sin(yaw) - v*np.cos(yaw))
             for u, v in [(6, 0), (-4, 4), (-4, -4)]]
    draw.polygon(arrow, fill="#2376db", outline="white")
    widgets["costmap_image"].image = np.asarray(image)
    widgets["costmap_state"] = state
