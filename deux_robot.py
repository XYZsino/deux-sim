"""Original DEUX asset registration; first-pose inspection, not calibrated drives."""
from pathlib import Path
import json
import os
import robosimstudio as rss
from robosimstudio.robots import register_embodiment, register_gripper, get_embodiment
from robosimstudio.specs.robot import GripperSpec, ActuationSpec
from deux_appearance import original_robot_visuals

SOURCE_HAND_OPEN = {'left': (0.0, 0.0, 0.0, -0.3, -0.2, 0.3, 0.2), 'right': (0.0, 0.0, 0.0, 0.3, 0.2, -0.3, -0.2)}

ROOT = Path(__file__).resolve().parent
os.environ["ROS_PACKAGE_PATH"] = str(ROOT / "assets/robot_source") + os.pathsep + os.environ.get("ROS_PACKAGE_PATH", "")
URDF = ROOT / "assets/robot_source/deux_description/urdf/deux/deux.urdf"
HAND_PARTS = ("thumb_joint_1", "thumb_joint_2", "thumb_joint_3", "index_joint_1", "index_joint_2", "third_joint_1", "third_joint_2")


def register_deux(*, source_drives=False):
    """Optionally use the referenced simulator's PD gains for drive probes.

    These are simulation priors, not identified hardware parameters. Retain
    URDF arm effort ceilings; do not copy the source's 400 Nm or gravcomp.
    The lift remains unactuated here and must be addressed before task replay.
    """
    key = "deux_source_drives_hands_open_v1" if source_drives else "deux_recording_inspection_hands_open_v1"
    try:
        get_embodiment(key)
    except KeyError:
        pass
    else:
        return key
    q = json.loads((ROOT / "ref/initial_state.json").read_text())
    arms = []
    for i, side in enumerate(("left", "right")):
        # Motor order is provisional until recording-driver correspondence is audited.
        finger_q = tuple(q[14 + 7*i:21 + 7*i])
        name = f"deux_{side}_{'source_drives' if source_drives else 'inspection'}_hands_open_v1"
        register_gripper(GripperSpec(
            name=name,
            finger_names=tuple(f"{side}_hand_{part}" for part in HAND_PARTS),
            finger_open_q=SOURCE_HAND_OPEN[side],
            finger_closed_q=finger_q,  # no fabricated open/close pose in inspection stage
            # Original URDF links, grouped as thumb versus the opposing fingers.
            # These also define the hands mirrored into deformable engines.
            finger_bodies=(
                tuple(f"{side}_hand_thumb_{k}" for k in (1, 2, 3)),
                tuple(f"{side}_hand_{finger}_{k}" for finger in ("index", "third") for k in (1, 2)),
            ),
            linear_travel=False,
            tcp_body=f"{side}_arm_hand",
        ))
        arms.append(rss.ArmSpec(
            name=side,
            joint_names=tuple(f"arm_{side[0]}_joint{k}" for k in range(1, 8)),
            ee_body_name=f"{side}_arm_hand",
            gripper=name,
            home_q=tuple(q[7*i:7*i+7]),
            home_gripper_q=finger_q,
        ))
    register_embodiment(rss.EmbodimentSpec(
        name=key, asset=rss.AssetSpec(path=str(URDF)),
        arms=tuple(arms), hull_colliders=True, reset_joint_q=True,
        appearance=original_robot_visuals,
        arm_actuation=ActuationSpec(target_ke=2500., target_kd=120., armature=.1,
            joint_damping=3.) if source_drives else None,
        gripper_actuation=ActuationSpec(target_ke=6., target_kd=.6, armature=.01,
            joint_damping=.4, effort_limit=2.) if source_drives else None,
    ))
    return key
