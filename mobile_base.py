"""Two force-limited prismatic drives approximate planar chassis travel."""
from dataclasses import replace
from xml.etree import ElementTree as ET
from pathlib import Path
import newton
import numpy as np

AXES = ("cafe_base_x","cafe_base_y","cafe_base_yaw")
def mobile_robot(source, destination, *, start_x=-.12):
    tree = ET.parse(source.asset.path)
    root = tree.getroot()
    for parent,child,name,axis in (("drive_origin","drive_slide",AXES[0],"1 0 0"),
                                  ("drive_slide","turn_mount",AXES[1],"0 1 0"),
                                  ("turn_mount","world",AXES[2],"0 0 1")):
        ET.SubElement(root,"link",name=parent)
        joint = ET.SubElement(root,"joint",name=name,type="revolute" if name==AXES[2] else "prismatic")
        ET.SubElement(joint,"parent",link=parent)
        ET.SubElement(joint,"child",link=child)
        ET.SubElement(joint,"axis",xyz=axis)
        ET.SubElement(joint,"limit",lower="-6",upper="6",effort="1400",velocity=".5")
    for name in ("drive_slide","turn_mount","world"):
        inertia=ET.SubElement(root.find(f"link[@name='{name}']"),"inertial")
        ET.SubElement(inertia,"mass",value=".01")
        ET.SubElement(inertia,"inertia",ixx=".0001",iyy=".0001",izz=".0001",ixy="0",ixz="0",iyz="0")
    reference = Path(__file__).resolve().parent / "assets/zed"
    camera = ET.parse(reference / "urdf/deux_fixed_zed2i.urdf").getroot()
    for element in camera:
        if element.tag in ("joint", "link") and element.get("name", "").startswith("zed_"):
            for mesh in element.iter("mesh"):
                mesh.set("filename", str(reference / "meshes/zed2i.stl"))
            root.append(element)
    tree.write(destination)
    def configure(builder, shapes):
        source.appearance(builder,shapes)
        for name in (*AXES,"lift_joint"):
            idx=builder.joint_label.index("deux/"+name)
            dof=builder.joint_qd_start[idx]
            if name == "cafe_base_x":
                builder.joint_q[builder.joint_q_start[idx]] = start_x
                builder.joint_target_q[dof] = start_x
            builder.joint_target_mode[dof]=int(newton.JointTargetMode.POSITION)
            builder.joint_target_ke[dof]=30000.
            builder.joint_target_kd[dof]=18000. if name == "lift_joint" else 1800.
    return replace(source,asset=replace(source.asset,path=str(destination)),appearance=configure)

