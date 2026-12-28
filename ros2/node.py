"""Bridge simulator topics, direct services, GUI revisions and the shared ROS action slot."""
from functools import partial
import json
import math
import os
from pathlib import Path
import time
from tempfile import NamedTemporaryFile
from threading import Lock

import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.task import Future
from rclpy.node import Node
from builtin_interfaces.msg import Time
from std_msgs.msg import Header, String
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, JointState
from rosgraph_msgs.msg import Clock
from trajectory_msgs.msg import JointTrajectory
from deux_lift_controller_interfaces.msg import LiftCommand
from deux_hand_msgs.msg import HandCtlMessage, TactileData
from std_srvs.srv import Trigger
from rclpy.qos import QoSProfile, DurabilityPolicy
from wire import request
from deux_sim_msgs.srv import Tool, SyncSkillList
from deux_sim_msgs.srv import CloseGripper, ExecuteTrajectory, LocalizeObject, MoveToPose, PlanMotion, SolveIK
from deux_sim_msgs.srv import GetCctv
from deux_sim_msgs.srv import ObserveShelf, NavigateTo, MoveWrist, SetGripper, MoveJoints
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields
from tool_catalog import TOOLS
from arm_action import ArmAction, positions

CAMS=("zed2i_left","left_wrist_rgb","right_wrist_rgb")
PREFIX=("/camera","/wrist_left","/wrist_right")
BUFFER=os.environ["DEUX_BUFFER"]
HOST_DIR=os.environ["DEUX_HOST_DIR"]


class LiveNode(Node):
    def __init__(self):
        super().__init__("deux_sim")
        self.pending={}
        description = String(data=Path(os.environ.get("DEUX_ROBOT_URDF", "/live/mobile_deux.urdf")).read_text())
        durable = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic in ("/robot_description","/arm/robot_description","/mobile/robot_description"):
            self.create_publisher(String,topic,durable).publish(description)
        self.tool_status=self.create_publisher(String,"/deux_sim/tool_status",10)
        self.pending_tool = None
        self.last_sample = time.monotonic()
        self.tool_slot = Lock()
        self.arm_action = ArmAction(self)
        self.sync_client = self.create_client(SyncSkillList, "/deux_sim/sync_skill_list")
        self.revision_call = None
        self.robot_status = self.create_publisher(String, "/state/status", durable)
        self.teleop = None
        self.create_timer(.5, self.publish_mode)
        group = ReentrantCallbackGroup()
        self.create_service(GetCctv, "/deux_sim/get_cctv", self.get_cctv, callback_group=group)
        for action in sorted({tool.action for tool in TOOLS.values()} - {"grasp"}):
            self.create_service(Tool, "/deux_sim/" + action,
                                partial(self.tool_request, self.run_tool, action), callback_group=group)
        for action, service in (("solve_ik", SolveIK), ("plan_motion", PlanMotion),
                                ("execute_trajectory", ExecuteTrajectory), ("move_to_pose", MoveToPose),
                                ("observe_shelf", ObserveShelf), ("navigate_to", NavigateTo),
                                ("move_wrist", MoveWrist), ("set_gripper", SetGripper), ("move_joints", MoveJoints),
                                ("localize_object", LocalizeObject), ("close_gripper", CloseGripper)):
            self.create_service(service, "/deux_sim/" + action,
                                partial(self.tool_request, self.manipulation, action), callback_group=group)
        for path, tool in TOOLS.items():
            if tool.action != "grasp":
                self.create_service(Trigger, "/deux_sim/" + path, self.tool_callback(path))
        self.last_warning=0
        self.clock_pub=self.create_publisher(Clock,"/clock",10)
        self.joints={k:self.create_publisher(JointState,k,10) for k in
                     ("/arm/joint_states","/mobile/joint_states","/deux/joint_states")}
        self.odom=self.create_publisher(Odometry,"/mobile/deux_mobile_controller/odom",10)
        self.ee={s:self.create_publisher(PoseStamped,f"/deux/{s}/ee_pose",10) for s in ("left","right")}
        self.tactile={s:self.create_publisher(TactileData,f"/hand/{s}/tactile",10) for s in self.ee}
        self.rgb=[self.create_publisher(Image,p+"/image_raw",1) for p in PREFIX]
        self.info=[self.create_publisher(CameraInfo,p+("/info" if i==0 else "/camera_info"),1) for i,p in enumerate(PREFIX)]
        self.depth=self.create_publisher(Image,"/deux/zed2i_left/depth",1)
        self.create_subscription(JointTrajectory,"/arm/deux_arm_controller/joint_trajectory",self.trajectory,10)
        self.create_subscription(Twist,"/mobile/cmd_vel",lambda m:self.queue("mobile",[m.linear.x,m.linear.y,m.angular.z]),10)
        self.create_subscription(LiftCommand,"/lift/control",lambda m:self.queue("lift",m.command),10)
        for side in self.ee:
            self.create_subscription(HandCtlMessage,f"/hand/{side}/cmd",lambda m,s=side:self.hand(s,m),10)
        self.create_service(Trigger,"/deux_sim/release_control",self.release)
        self.create_timer(1/30,self.tick)

    def publish_mode(self):
        # The bridge cannot read the input mode of a remote teleop process.
        mode = "controller" if "teleop" in self.get_node_names() else "off"
        if self.arm_action.session and mode != self.teleop:
            self.teleop = mode
            status = dict(mode="standby", hand_type="deux", teleop=mode)
            self.robot_status.publish(String(data=json.dumps(status)))

    def tool_callback(self,name):
        def start(req,res):
            try:
                result = self.start_tool(name)
                res.success = result["ok"]
                res.message = json.dumps(result)
            except Exception as exc:
                res.success=False
                res.message=str(exc)
            return res
        return start

    def start_tool(self, name):
        code = (f"import json, sys; sys.path.insert(0,{HOST_DIR!r}) if {HOST_DIR!r} not in sys.path else None; "
                f"import deux_sim_io; print(json.dumps(deux_sim_io.start_tool(live,{name!r})))")
        reply = request(Path("/live/ctl.sock"), dict(cmd="eval", code=code), timeout=5)
        return json.loads(reply["stdout"]) if reply["ok"] else reply

    async def tool_request(self, callback, action, req, res):
        if action in ("localize_object", "observe_shelf"):
            return await callback(action, req, res)
        if not self.tool_slot.acquire(blocking=False):
            res.message = "Tool already running."
            return res
        try:
            return await callback(action, req, res)
        finally:
            self.tool_slot.release()

    async def run_tool(self, action, req, res):
        path = f"{action}/{req.side}/{req.object}"
        if path not in TOOLS:
            res.message = "Expected side left/right and object cola/gopizza/breadbag/mochi_blueberry."
            return res
        try:
            started = self.start_tool(path)
            if not started["ok"]:
                res.message = started["error"]
                return res
            await self.wait_for_tool(started, res)
        except Exception as exc:
            res.message = str(exc)
        return res

    async def wait_for_tool(self, started, res):
        future = Future()
        self.pending_tool = (started["pid"], started["serial"], future)
        try:
            result = await future
        finally:
            self.pending_tool = None
        res.success = result["how"] == "finished"
        res.message = result.get("error") or result["how"]
        if res.success and "result" in result:
            set_message_fields(res, result["result"])

    def get_cctv(self, req, res):
        try:
            with NamedTemporaryFile(dir=BUFFER) as frame:
                code = (f"_frame = get_cctv(); _frame.tofile({frame.name!r}); "
                        "print(_frame.shape[0], _frame.shape[1], round(sim.time*1e9))")
                reply = request(Path("/live/ctl.sock"), dict(cmd="eval", code=code), timeout=30)
                if not reply["ok"]:
                    raise RuntimeError(reply["error"])
                height, width, ns = map(int, reply["stdout"].strip().splitlines()[-1].split())
                pixels = frame.read()
            if len(pixels) != width * height * 3:
                raise ValueError("Incomplete CCTV frame")
            stamp = Time(sec=ns//10**9, nanosec=ns%10**9)
            res.image = Image(header=Header(stamp=stamp, frame_id="cctv_optical"), height=height,
                              width=width, encoding="rgb8", step=width*3, data=pixels)
            res.success = True
        except Exception as exc:
            res.message = str(exc)
        return res

    async def manipulation(self, action, req, res):
        try:
            args = json.dumps(message_to_ordereddict(req), allow_nan=False)
            code = (f"import sys,json; sys.path.insert(0,{HOST_DIR!r}) if {HOST_DIR!r} not in sys.path else None; "
                    f"import manipulation; print(json.dumps(manipulation.dispatch(live,{action!r},json.loads({args!r}))))")
            timeout = 300 if action in ("solve_ik", "plan_motion", "move_to_pose") else 30
            reply = request(Path("/live/ctl.sock"), dict(cmd="eval", code=code, timeout=timeout), timeout=timeout)
            if not reply["ok"]:
                raise RuntimeError(reply["error"].strip().splitlines()[-1])
            value = json.loads(reply["stdout"].strip().splitlines()[-1])
            if "serial" in value:
                await self.wait_for_tool(value, res)
            else:
                set_message_fields(res, value)
                res.success = True
                res.message = "finished"
        except Exception as exc:
            res.message = str(exc)
        return res

    def queue(self,key,value):
        self.pending[key] = (key, value, self.arm_action.session)

    def release(self,req,res):
        self.pending.clear()
        self.queue("release",None)
        res.success=True
        res.message="Release queued"
        return res

    def trajectory(self,m):
        self.queue("arm", positions(m))

    def hand(self,side,msg):
        if msg.action_state==2 and not msg.motors:
            self.queue(side,2)
        else: self.get_logger().warning("Only DEUX open preset (action_state=2) is calibrated; command ignored.")

    def tick(self):
        cams=[i for i in range(3) if self.rgb[i].get_subscription_count() or self.info[i].get_subscription_count()
              or (i==0 and self.depth.get_subscription_count())]
        commands = list(self.pending.values())
        self.pending.clear()
        goal = self.arm_action.command()
        manager = self.manager_status()
        pending = self.pending_tool
        serial = pending[1] if pending else None
        code=(f'import sys,json,os; _ros_path={HOST_DIR!r}; sys.path.insert(0,_ros_path) if _ros_path not in sys.path else None; '
              f'import deux_sim_io; print(json.dumps(dict(deux_sim_io.exchange(live,json.loads({json.dumps(commands)!r}),{cams!r},{BUFFER!r},{goal!r},{manager!r}),contacts=live.ns["hand_contacts"](live.sim),tactile=live.ns["finger_forces"](live.sim),pid=os.getpid(),tool_result=live.ended.get({serial}))))')
        try:
            reply=request(Path("/live/ctl.sock"),dict(cmd="eval",code=code),timeout=8)
            if not reply["ok"]:raise RuntimeError(reply["error"])
            s=json.loads(reply["stdout"])
            if pending:
                pid, _, future = pending
                if not future.done():
                    if s["pid"] != pid:
                        future.set_exception(RuntimeError("Simulator restarted during tool execution."))
                    elif s["tool_result"]:
                        future.set_result(s["tool_result"])
            self.publish_sample(s,cams)
            if s.get("revision_request"):
                self.submit_revision(s["revision_request"])
        except Exception as exc:
            if goal:
                self.arm_action.update(dict(error="Bridge unavailable", code=-1), None)
            if pending and not pending[2].done():
                pending[2].set_exception(RuntimeError(f"Tool outcome unavailable: {exc}"))
            if time.monotonic()-self.last_warning>3:
                self.get_logger().warning(str(exc))
                self.last_warning=time.monotonic()

    def manager_status(self):
        manager = self.arm_action.manager
        if self.revision_call:
            plan_id, future, started = self.revision_call
            if time.monotonic() - started > 3:
                if future and not future.done():
                    self.sync_client.remove_pending_request(future)
                self.revision_call = None
            elif manager and (future is None or future.done()):
                accepted = False
                message = "Manager 연결 실패"
                if future is not None:
                    try:
                        response = future.result()
                        accepted = response.accepted
                        message = ("접수" if accepted else "거절") + " · " + response.message
                    except Exception as exc:
                        message = str(exc)
                manager = dict(manager, reply=dict(plan_id=plan_id, message=message, accepted=accepted))
        return manager

    def submit_revision(self, request):
        future = None
        if self.sync_client.service_is_ready():
            try:
                future = self.sync_client.call_async(SyncSkillList.Request(**request))
            except Exception as exc:
                self.get_logger().warning(str(exc))
        self.revision_call = request["plan_id"], future, time.monotonic()

    def publish_sample(self,s,cams):
        self.last_sample = time.monotonic()
        s["tool"]["session"] = s["session"]
        s["tool"]["hand_contacts"] = s["contacts"]
        grasp = self.arm_action.grasp
        if grasp and time.monotonic() - self.arm_action.last_heartbeat < 1:
            if not grasp["how"] and s["tool"]["running"].get("name") == "RunSimSkill":
                s["tool"]["running"].update(name=grasp["name"], serial=grasp["serial"])
            elif grasp["how"] and (s["tool"]["last"] or {}).get("serial") == grasp["last_serial"]:
                s["tool"]["last"] = grasp
        self.tool_status.publish(String(data=json.dumps(s["tool"])))
        for err in s["errors"]: self.get_logger().warning(err)
        ns=round(s["time"]*1e9)
        stamp=Time(sec=ns//10**9,nanosec=ns%10**9)
        if s["session"] != self.arm_action.session:
            self.arm_action.session = s["session"]
            self.publish_mode()
        self.arm_action.update(s["goal"], stamp)
        self.clock_pub.publish(Clock(clock=stamp))
        names=s["names"]
        for topic,pub in self.joints.items():
            ids=[i for i,n in enumerate(names) if topic.startswith("/deux/") or
                 (topic.startswith("/arm/") and n.startswith("arm_")) or
                 (topic.startswith("/mobile/") and n.endswith(("_steer_joint","_drive_joint")))]
            pub.publish(JointState(header=Header(stamp=stamp),name=[names[i] for i in ids],
                position=[s["q"][i] for i in ids],velocity=[s["v"][i] for i in ids]))
        x,y,yaw=s["q"][:3];vx,vy,w=s["v"][:3]
        od=Odometry(header=Header(stamp=stamp,frame_id="odom"),child_frame_id="base_link")
        od.pose.pose.position.x=x;od.pose.pose.position.y=y
        od.pose.pose.orientation.z=math.sin(yaw/2);od.pose.pose.orientation.w=math.cos(yaw/2)
        od.twist.twist.linear.x=math.cos(yaw)*vx+math.sin(yaw)*vy
        od.twist.twist.linear.y=-math.sin(yaw)*vx+math.cos(yaw)*vy
        od.twist.twist.angular.z=w
        self.odom.publish(od)
        for side,pub in self.ee.items():
            msg=PoseStamped(header=Header(stamp=stamp,frame_id="base_link"))
            p,q=msg.pose.position,msg.pose.orientation
            p.x,p.y,p.z,q.x,q.y,q.z,q.w=s["ee"][side]
            pub.publish(msg)
        for side,pub in self.tactile.items():
            thumb,index,third=s["tactile"][side]
            pub.publish(TactileData(f1=[thumb],f2=[index],f3=[third]))
        for i in cams:
            name=CAMS[i];header=Header(stamp=stamp,frame_id=name+"_optical")
            k=s["calibration"][name]
            distortion = s.get("distortion", {}).get(name)
            self.info[i].publish(CameraInfo(header=header,width=640,height=480,distortion_model="equidistant" if distortion else "plumb_bob",
                k=k,d=distortion or [0.]*5,r=np.eye(3).ravel().tolist(),p=np.c_[np.reshape(k,(3,3)),np.zeros(3)].ravel().tolist()))
            if self.rgb[i].get_subscription_count():
                self.rgb[i].publish(Image(header=header,width=640,height=480,encoding="rgb8",step=1920,
                    data=(Path(BUFFER)/(name+"rgb")).read_bytes()))
            if i==0 and self.depth.get_subscription_count():
                self.depth.publish(Image(header=header,width=640,height=480,encoding="32FC1",step=2560,
                    data=(Path(BUFFER)/(name+"depth")).read_bytes()))


if __name__=="__main__":
    rclpy.init()
    node=LiveNode()
    executor = MultiThreadedExecutor(num_threads=5)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
