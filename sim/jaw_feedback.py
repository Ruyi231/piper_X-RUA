"""Bounded closing travel and contact-dependent PD preload for measured grasps."""
import mujoco as mj
import numpy as np


def minimum_gap(width_mm):
    # Match the executor's measured-width tolerance. Never seek zero opening.
    return max(1.2, width_mm - min(12., width_mm*.45))


class JawFeedback:
    """One close command. Feedback uses only the jaw encoders and contacts."""

    def __init__(self, model, arm, stop, width_mm, report):
        self.stop_gap = stop[0]-stop[1]
        self.loaded = False
        self.report = report
        self.pads = tuple(model.geom(arm+'_pad'+n).id for n in '12')
        self.shanks = tuple(model.geom(arm+'_shank'+n).id for n in '12')
        self.preload = 0.
        self.touched = False
        actuator = model.actuator(arm+'_gripper_joint1')
        # Convert a bounded holding force to PD position bias per finger.
        self.hold = .95*actuator.forcerange[1]/actuator.gainprm[0]
        if report is not None:
            report.update(expected_mm=round(float(width_mm), 3), stop_mm=round(float(1000*self.stop_gap), 3),
                          peak_penetration_mm=0., peak_normal_n=0.)

    def drive(self, d, motion):
        ref = motion.controls[min(motion.index, len(motion.controls)-1)]
        if motion.contact_body is not None:
            # Do not replay the remaining free-space curve against a load.
            # Build squeeze over ~40 ms only while both pads have contact.
            self.preload = min(self.hold, self.preload + .11*d.model.opt.timestep)
            q = d.qpos[motion.joints]
            bias = max(0., (q[0]-q[1])/2-self.preload)
            ref = (bias, -bias)
        else:
            self.preload = 0.
            if self.touched:
                # A slipping or one-sided contact must not trigger a jump to
                # a free-space setpoint that advanced during force control.
                q = d.qpos[motion.joints]
                bias = max(ref[0], (q[0]-q[1])/2-.0006)
                ref = (bias, -bias)
        d.ctrl[motion.joints] = ref

    def overtravel(self, d, motion):
        q = d.qpos[motion.joints]
        # Small solver/encoder allowance; preload is NOT additional free travel.
        return q[0]-q[1] < self.stop_gap-.00065

    def sample(self, d, body):
        forces = [0., 0.]
        shank = penetration = 0.
        wrench = np.empty(6)
        for i, pair in enumerate(d.contact.geom):
            for finger, other in (pair, pair[::-1]):
                if finger not in self.pads and finger not in self.shanks:
                    continue
                mj.mj_contactForce(d.model, d, i, wrench)
                penetration = max(penetration, -1000*d.contact[i].dist)
                if finger in self.shanks:
                    shank += float(wrench[0])
                elif body is None or d.model.geom_bodyid[other] == body:
                    forces[self.pads.index(finger)] += float(wrench[0])
        self.touched |= max(forces) > .25
        self.loaded = body is not None and min(forces) > .25 and self.preload >= self.hold
        if self.report is not None:
            self.report.update(pad_normal_n=[round(f, 3) for f in forces], bilateral=body is not None,
                               shank_normal_n=round(shank, 3),
                               peak_normal_n=round(max(self.report['peak_normal_n'], shank, *forces), 3),
                               peak_penetration_mm=round(max(self.report['peak_penetration_mm'], float(penetration)), 3))
