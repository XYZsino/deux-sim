from motion_primitives import Motion
from robosimstudio.solvers.motion.gripper import Gripper
import numpy as np


class HeldGripper(Gripper):
    """Make the demonstrated finger targets the closed end of the panel slider until release."""

    def __init__(self, panel, targets):
        previous = panel.gripper
        self.original = previous.original if isinstance(previous, HeldGripper) else previous
        self.panel = panel
        super().__init__(previous.model, previous.coords, open_q=previous.open_q,
                         closed_q=targets[previous.coords], span=previous.span,
                         width_coords=previous.width_coords)
        self.command = 1.

    def apply(self, joint_target_q):
        super().apply(joint_target_q)
        if self.command == 0.:
            self.original.command = 0.
            self.panel.gripper = self.original

# Right-hand joint targets for the v6 fold at a 620 mm dock distance.
ARM = np.array([.322082, .521964, -.370454, -1.955878, -.954742, -.211879, -.500740])
PINCH = np.array([0., -1.327, .315, .819, 1.543, -1.530, -.122])


# Mirrored right-arm IK waypoints for the 617 mm dock.
MOCHI_LIFT = -.10
MOCHI_REACH_CONTROL = np.array([.1, .48, -.35, -2.08, -.5, -.1, -.3])
MOCHI_HIGH = np.array([.616181, .481193, -.427250, -1.824840, -.586557, -.656668, -.697425])
MOCHI_HOVER = np.array([.406587, .462275, -.556619, -1.523614, -.815604, -.197476, -.468573])
MOCHI_GRASP = np.array([0.3851018, 0.44178772, -0.57750668, -1.43127736, -0.84862776, -0.10382024, -0.42574428])
MOCHI_OPEN = np.array([0., -.46, .18, .6, .7, -.6, -.7])
MOCHI_PINCH = np.array([0., -1.06, .29, .99, 1.19, -.99, -1.19])
MOCHI_HOLD = np.array([-.12, -1.02, .36, .76, 1.12, -.76, -1.12])


def lift(sim, session, target, contacts):
    mochi = target.startswith("mochi")
    with Motion(sim, session, "right") as m:
        body = m.data.body(target)
        start = body.xpos[2]
        group = np.r_[m.arm, m.fingers]

        def held():
            touching = contacts(sim)
            if touching != {"left": [], "right": [target]}:
                raise RuntimeError(f"Expected right-hand grasp of {target}, got {touching}")

        if mochi:
            yield from m.move(m.axes, [MOCHI_LIFT+.004], 2.5)
            yield from m.move(group, np.r_[MOCHI_HOVER, MOCHI_OPEN], 2.,
                              bend=np.r_[MOCHI_REACH_CONTROL, MOCHI_OPEN])
            yield from m.move(group, np.r_[MOCHI_GRASP, MOCHI_PINCH], 1.22,
                              windows=np.repeat([[0., .50], [.64, 1.]], 7, axis=1))
            yield from m.move(group, np.r_[MOCHI_HIGH, MOCHI_HOLD], 1.7, check=held)
        else:
            yield from m.move(m.arm, ARM, 1.6)
            yield from m.move(m.axes, [-.146], 1.8)
            for _ in range(round(.5 * m.hz)):
                yield
            yield from m.move(m.fingers, PINCH, .65)
            yield from m.move(m.axes, [-.011], 1.6, check=held)
        for _ in range(round(m.hz)):
            yield
            held()
        if body.xpos[2] - start < .08:
            raise RuntimeError("Lift below 80 mm")
        m.panel.gripper = HeldGripper(m.panel, m.values)
        m.panel.grip_request = 1.
