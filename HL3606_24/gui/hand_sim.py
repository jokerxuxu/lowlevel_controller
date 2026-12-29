"""Headless, simulation-only joint-target interface. No serial connection."""
import numpy as np
from joint_controller import JointController, HERE


class HandSim:
    def __init__(self, stiffness=450., damping=1.5, preload=.15, *, profile=None):
        self.controller = JointController(profile) if profile else JointController()
        self.model = m = self.controller.model
        self.mj = self.controller.mj
        self.data = self.mj.MjData(m)
        self.k, self.b, self.preload = stiffness, damping, preload
        self.sign = np.array([1 if self.controller.routed or j.endswith('sway') else -1 for j in self.controller.joints])
        self.reset()

    @classmethod
    def routed(cls):
        import json
        from simulation_profile import simulation_profile
        profile = simulation_profile()
        cfg = json.loads(profile.read_text())
        return cls(cfg["tendon_N_m"], cfg["tendon_Ns_m"], cfg["preload_N"], profile=profile)

    def step_angles(self, angles, substeps=20):
        """Absolute degrees. Omitted joints target their reference position."""
        if set(angles) - set(self.controller.joints):
            raise ValueError("Unknown joint")
        return self.step([angles.get(j,0.) for j in self.controller.joints], substeps)

    def step_tension(self, forces, substeps=20):
        forces = np.asarray(forces, dtype=float)
        if (forces.shape != (self.model.nu,) or not np.isfinite(forces).all()
                or not isinstance(substeps,int) or substeps < 1
                or np.any(forces < 0) or np.any(forces > self.model.actuator_ctrlrange[:,1])):
            raise ValueError("Invalid tensile force or step count")
        self.data.ctrl[:] = forces
        self.mj.mj_step(self.model,self.data,nstep=substeps)
        self.mj.mj_forward(self.model,self.data)
        return self.observe()

    def reset(self):
        self.mj.mj_resetData(self.model, self.data)
        self.mj.mj_forward(self.model, self.data)
        return self.observe()

    def observe(self):
        d = self.data
        return dict(q_deg=self.sign*np.rad2deg(d.qpos), dq_deg_s=self.sign*np.rad2deg(d.qvel),
                    takeup_mm=self.controller.reference-d.ten_length*1000, tension_N=d.ctrl.copy(), ddq_rad_s2=d.qacc.copy(), time_s=d.time)

    def step(self, target_deg, substeps=20):
        """Absolute targets in controller joint order. Default 50 Hz policy, 1 kHz physics."""
        if np.shape(target_deg) != (self.model.njnt,) or not isinstance(substeps,int) or substeps < 1:
            raise ValueError('Expected one angle per joint and positive integer substeps')
        q = dict(zip(self.controller.joints, target_deg))
        target_mm = self.controller.takeup(q)
        return self.step_takeup(list(target_mm.values()), substeps)

    def step_takeup(self, takeup_mm, substeps=20, *, isolated=None):
        """Absolute shortening from neutral in controller.tendons order, in mm."""
        takeup = np.asarray(takeup_mm, dtype=float)
        if (takeup.shape != (self.model.ntendon,) or not np.isfinite(takeup).all()
                or not isinstance(substeps,int) or substeps < 1
                or np.any(takeup >= self.controller.reference)):
            raise ValueError("Invalid tendon take-up or step count")
        requested = (self.controller.reference-takeup)*.001
        if isolated is not None:
            active = self.controller.tendons.index(isolated)
            mask = np.arange(self.model.ntendon) != active
        d = self.data
        for _ in range(substeps):
            force = self.k*(d.ten_length-requested)+self.b*d.ten_velocity
            if isolated is not None:
                force[mask] = 0.
                if d.ten_length[active] < requested[active]:
                    force[active] = 0.
            else:
                force += self.preload
            d.ctrl[:] = np.clip(force, *self.model.actuator_ctrlrange.T)
            self.mj.mj_step(self.model, d)
            self.mj.mj_forward(self.model, d)
        return self.observe()


if __name__ == '__main__':
    sim = HandSim()
    target = np.zeros(16)
    target[:4] = [0,20,30,15]
    for _ in range(50):
        obs = sim.step(target)
    print('index target / simulated angles (deg)',target[:4],obs['q_deg'][:4].round(2))
    print('index tension (N)',obs['tension_N'][:5].round(3))
