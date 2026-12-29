"""Joint commands for the fixed DEUX robot."""
import mujoco
import numpy as np


class Motion:
    """Own the simulation controls for one sequence of primitive commands."""

    def __init__(self, sim, session, side):
        self.sim = sim
        self.panels = list(session.arms.values())
        self.panel = session.arms[side]
        self.solver = sim.pipeline.solver
        self.model = self.solver.mj_model
        self.data = self.solver.mj_data
        self.ctrl = sim.pipeline.control.joint_target_q
        self.values = self.ctrl.numpy().copy()
        self.hz = sim.pipeline.control_hz
        names = ("lift_joint",)
        self.axes = sim.model.joint_qd_start.numpy()[[sim.model.joint_label.index("deux/"+n) for n in names]]
        self.arm = np.asarray(self.panel.ik.arm_dofs)
        self.fingers = np.asarray(self.panel.gripper.coords)
        self.wrist_id = self.model.body(f"deux_{side}_arm_hand").id
        self.arm_joints = np.array([self.model.joint(f"deux_arm_{side[0]}_joint{i}").id for i in range(1, 8)])
        # The DEUX drive targets refer to single-axis joints preceding the scene's free bodies.
        self.joint_ids = self.model.actuator_trnid[:, 0]

    def __enter__(self):
        self.previous = [p.suspended for p in self.panels]
        self.interval = self.solver.update_data_interval
        if self.sim.step_count == 0:
            self.solver._update_mjc_data(self.data, self.sim.model, self.sim.state)
            mujoco.mj_forward(self.model, self.data)
        self.solver.update_data_interval = 0
        for p in self.panels:
            p.suspended = True
        return self

    def __exit__(self, *_):
        self.solver.update_data_interval = self.interval
        try:
            for p in self.panels:
                p.aim(*p.ik.ee_pose(self.sim.state), moving=False)
        finally:
            for p, previous in zip(self.panels, self.previous):
                p.suspended = previous

    def measured(self, indices):
        return self.data.qpos[self.model.jnt_qposadr[self.joint_ids[indices]]].copy()

    def move(self, indices, goals, seconds, *, check=None, tolerance=None, bend=None, windows=None):
        """Interpolate targets with an optional quadratic Bézier control point or
        per-joint start/end fractions (two rows). Keep the lift linear.
        """
        indices = np.atleast_1d(indices)
        goals = np.atleast_1d(np.asarray(goals, dtype=float))
        if (indices.ndim != 1 or not np.issubdtype(indices.dtype, np.integer)
                or np.any(indices < 0) or np.any(indices >= len(self.joint_ids))
                or len(indices) != len(set(indices)) or not len(indices)):
            raise ValueError("Expected distinct DEUX drive indices")
        if goals.shape != indices.shape or not np.isfinite(goals).all() or not np.isfinite(seconds) or seconds <= 0:
            raise ValueError("Expected a finite goal for each drive and a positive duration")
        joints = self.joint_ids[indices]
        limits = self.model.jnt_range[joints]
        limited = self.model.jnt_limited[joints].astype(bool)
        if np.any(limited & ((goals < limits[:, 0] - 1e-5) | (goals > limits[:, 1] + 1e-5))):
            raise ValueError(f"Drive target outside joint range: {indices.tolist()}, {goals.tolist()}")
        if bend is not None or windows is not None:
            if self.axes[0] in indices or (bend is not None and windows is not None):
                raise ValueError("Use one trajectory profile on non-lift joints only")
        if bend is not None:
            bend = np.asarray(bend, dtype=float)
            if (bend.shape != goals.shape or not np.isfinite(bend).all()
                    or np.any(limited & ((bend < limits[:, 0]) | (bend > limits[:, 1])))):
                raise ValueError("Invalid joint control point")
        if windows is not None:
            windows = np.asarray(windows, dtype=float)
            if (windows.shape != (2, len(indices)) or not np.isfinite(windows).all()
                    or np.any(windows[0] < 0) or np.any(windows[1] > 1) or np.any(windows[0] >= windows[1])):
                raise ValueError("Invalid joint timing windows")
        if tolerance is not None and (not np.all(np.isfinite(tolerance)) or np.any(np.asarray(tolerance) < 0)):
            raise ValueError("Expected finite nonnegative tracking tolerance")
        start = self.values[indices].copy()
        steps = max(1, int(np.ceil(seconds*self.hz)))
        for i in range(1, steps + 1):
            t = i / steps
            if windows is not None:
                t = np.clip((t - windows[0]) / (windows[1] - windows[0]), 0., 1.)
            u = t**3 * (10 + t*(-15 + 6*t))
            if bend is not None:
                self.values[indices] = (1-u)**2*start + 2*u*(1-u)*bend + u*u*goals
            else:
                self.values[indices] = start + (goals-start) * np.where(indices == self.axes[0], t, u)
            self.ctrl.assign(self.values)
            yield
            if check:
                check()
        if tolerance is not None:
            for _ in range(round(self.hz)):
                if np.all(abs(self.measured(indices)-goals) <= tolerance):
                    return
                yield
                if check:
                    check()
            if np.any(abs(self.measured(indices)-goals) > tolerance):
                raise RuntimeError(f"Joint tracking error: {(self.measured(indices)-goals).round(3).tolist()}")
