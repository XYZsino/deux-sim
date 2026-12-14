"""ROS Jazzy topic interface for the running DEUX GUI."""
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
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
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
from deux_hand_msgs.msg import HandCtlMessage
from std_srvs.srv import Trigger
from rclpy.qos import QoSProfile, DurabilityPolicy
from wire import request
from deux_sim_msgs.srv import Grasp, SubmitPlan, Tool, SyncSkillList, GetPlan
from deux_sim_msgs.srv import CloseGripper, ExecuteTrajectory, LocalizeObject, MoveToPose, PlanMotion, SolveIK
from deux_sim_msgs.srv import GetCctv
from deux_sim_msgs.srv import ObserveShelf, NavigateTo, MoveWrist, SetGripper, MoveJoints
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields
from tool_catalog import TOOLS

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
        self.plan_pub = self.create_publisher(String, "/deux_sim/plan_status", durable)
        self.previous_plan = None
        self.create_service(SubmitPlan, "/deux_sim/submit_plan", self.submit_plan)
        self.pending_tool = None
        self.behavior_pub = self.create_publisher(String, "/deux_sim/behavior_status", durable)
        self.last_sample = time.monotonic()
        self.last_report = 0
        self.create_timer(0.5, self.watchdog, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_service(SyncSkillList, "/deux_sim/sync_skill_list", self.sync_skill_list,
                            callback_group=ReentrantCallbackGroup())
        self.create_service(GetPlan, "/deux_sim/get_plan", self.get_plan,
                            callback_group=MutuallyExclusiveCallbackGroup())
        self.tool_slot = Lock()
        group = ReentrantCallbackGroup()
        self.create_service(GetCctv, "/deux_sim/get_cctv", self.get_cctv, callback_group=group)
        for action in sorted({tool.action for tool in TOOLS.values()}):
            service_type = Grasp if action == "grasp" else Tool
            self.create_service(service_type, "/deux_sim/" + action,
                                partial(self.tool_request, self.run_tool, action), callback_group=group)
        for action, service in (("solve_ik", SolveIK), ("plan_motion", PlanMotion),
                                ("execute_trajectory", ExecuteTrajectory), ("move_to_pose", MoveToPose),
                                ("observe_shelf", ObserveShelf), ("navigate_to", NavigateTo),
                                ("move_wrist", MoveWrist), ("set_gripper", SetGripper), ("move_joints", MoveJoints),
                                ("localize_object", LocalizeObject), ("close_gripper", CloseGripper)):
            self.create_service(service, "/deux_sim/" + action,
                                partial(self.tool_request, self.manipulation, action), callback_group=group)
        for path in TOOLS:
            self.create_service(Trigger, "/deux_sim/" + path, self.tool_callback(path))
        self.last_warning=0
        self.clock_pub=self.create_publisher(Clock,"/clock",10)
        self.joints={k:self.create_publisher(JointState,k,10) for k in
                     ("/arm/joint_states","/mobile/joint_states","/deux/joint_states")}
        self.odom=self.create_publisher(Odometry,"/mobile/deux_mobile_controller/odom",10)
        self.ee={s:self.create_publisher(PoseStamped,f"/deux/{s}/ee_pose",10) for s in ("left","right")}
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

    def watchdog(self):
        age = time.monotonic() - self.last_sample
        if age > 2:
            self.behavior_pub.publish(String(data=json.dumps(
                dict(manager_state="unavailable", sample_age_sec=age))))

    def behavior_call(self, expression, timeout=5):
        code = (f"import sys,json; sys.path.insert(0,{HOST_DIR!r}) if {HOST_DIR!r} not in sys.path else None; "
                f"import plan_executor,behavior_manager; print(json.dumps({expression}))")
        reply = request(Path("/live/ctl.sock"), dict(cmd="eval", code=code, timeout=timeout), timeout=timeout)
        if not reply["ok"]:
            raise RuntimeError(reply["error"])
        return json.loads(reply["stdout"].strip().splitlines()[-1])

    def sync_skill_list(self, req, res):
        try:
            args = json.dumps(message_to_ordereddict(req), allow_nan=False)
            res.accepted, res.message = self.behavior_call(
                f"plan_executor.sync_skill_list(live,deadline={time.monotonic()+5!r},received_at={time.time()!r},**json.loads({args!r}))")
        except Exception as exc:
            res.message = str(exc)
        return res

    def get_plan(self, req, res):
        try:
            plan = self.behavior_call(f"behavior_manager.result(live,{req.episode_id!r},{req.plan_id!r})", timeout=12)
            res.found = plan is not None
            res.status_json = json.dumps(plan)
        except Exception as exc:
            res.status_json = json.dumps(dict(error=str(exc)))
        return res

    def submit_plan(self, req, res):
        try:
            res.accepted, res.message = self.behavior_call(
                f"plan_executor.submit(live,{req.plan_id!r},{list(req.steps)!r},{req.replaces_plan_id!r},received_at={time.time()!r})")
        except Exception as exc:
            res.message = str(exc)
        return res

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
            res.message = "Expected side left/right and object cola/gopizza."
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
        self.pending[key]=value

    def release(self,req,res):
        self.pending.clear()
        self.queue("release",None)
        res.success=True
        res.message="Release queued"
        return res

    def trajectory(self,m):
        self.queue("arm",[list(m.joint_names),[p.time_from_start.sec+p.time_from_start.nanosec/1e9 for p in m.points],
                          [list(p.positions) for p in m.points]])

    def hand(self,side,msg):
        if msg.action_state==2 and not msg.motors:
            self.queue(side,2)
        else: self.get_logger().warning("Only DEUX open preset (action_state=2) is calibrated; command ignored.")

    def tick(self):
        cams=[i for i in range(3) if self.rgb[i].get_subscription_count() or self.info[i].get_subscription_count()
              or (i==0 and self.depth.get_subscription_count())]
        sent_at = time.monotonic()
        commands=list(self.pending.items())
        self.pending.clear()
        pending = self.pending_tool
        serial = pending[1] if pending else None
        code=(f'import sys,json,os; _ros_path={HOST_DIR!r}; sys.path.insert(0,_ros_path) if _ros_path not in sys.path else None; '
              f'import deux_sim_io,behavior_manager; print(json.dumps(dict(deux_sim_io.exchange(live,json.loads({json.dumps(commands)!r}),{cams!r},{BUFFER!r},{sent_at!r}),behavior=behavior_manager.heartbeat(live),pid=os.getpid(),tool_result=live.ended.get({serial}))))')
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
        except Exception as exc:
            if pending and not pending[2].done():
                pending[2].set_exception(RuntimeError(f"Tool outcome unavailable: {exc}"))
            if time.monotonic()-self.last_warning>3:
                self.get_logger().warning(str(exc))
                self.last_warning=time.monotonic()

    def publish_sample(self,s,cams):
        self.last_sample = time.monotonic()
        s["plan"] = s["behavior"]["plan"]
        if self.last_sample - self.last_report >= 0.1 or s["plan"] != self.previous_plan:
            self.behavior_pub.publish(String(data=json.dumps(s["behavior"])))
            self.last_report = self.last_sample
        if s["plan"] != self.previous_plan:
            self.plan_pub.publish(String(data=json.dumps(s["plan"])))
            self.previous_plan = s["plan"]
        self.tool_status.publish(String(data=json.dumps(s["tool"])))
        for err in s["errors"]: self.get_logger().warning(err)
        ns=round(s["time"]*1e9)
        stamp=Time(sec=ns//10**9,nanosec=ns%10**9)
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
