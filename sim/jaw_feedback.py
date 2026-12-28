"""MuJoCo pad sensors and symmetric force-to-PD adapter for an adaptive close."""
import mujoco as mj
import numpy as np

from shared.feedback import JawReading
from shared.grip_control import AdaptiveClose


class JawFeedback:
    def __init__(self, model, arm, minimum_mm, report, *, require_load):
        actuator = model.actuator(arm+'_gripper_joint1')
        self.kp = float(actuator.gainprm[0])
        limit = float(actuator.forcerange[1])
        self.control = AdaptiveClose(.35*limit, .95*limit, minimum_mm)
        self.require_load = require_load
        self.report = report
        self.pads = tuple(model.geom(arm+'_pad'+n).id for n in '12')
        self.shanks = tuple(model.geom(arm+'_shank'+n).id for n in '12')
        if report is not None:
            report.update(stop_mm=minimum_mm, peak_penetration_mm=0., peak_normal_n=0.)

    def drive(self, d, motion):
        if self.control.phase == 'closing':
            ref = motion.controls[min(motion.index, len(motion.controls)-1)]
        else:
            q = d.qpos[motion.joints]
            bias = max(self.control.minimum_mm/2000, (q[0]-q[1])/2-self.control.effort_n/self.kp)
            ref = (bias, -bias)
        d.ctrl[motion.joints] = ref

    def sample(self, d, body, joints):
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
        q = d.qpos[joints]
        reading = JawReading(float((q[0]-q[1])*1000), body is not None, tuple(forces))
        if self.report is not None:
            self.report.update(pad_normal_n=[round(f, 3) for f in forces], bilateral=reading.bilateral,
                               shank_normal_n=round(shank, 3),
                               peak_normal_n=round(max(self.report['peak_normal_n'], shank, *forces), 3),
                               peak_penetration_mm=round(max(self.report['peak_penetration_mm'], float(penetration)), 3))
        return reading

    def update(self, d, motion, body):
        reading = self.sample(d, body, motion.joints)
        if body != motion.contact_body:
            self.control.stable_s = 0.
            motion.contact_body = body
        speed = float(np.max(abs(d.qvel[motion.joints]))*1000)
        stop = reading.opening_mm <= self.control.minimum_mm+.01 and speed < .5
        reason = self.control.update(reading, speed, d.model.opt.timestep, at_stop=stop)
        if reason is None and (motion.index-len(motion.controls))*d.model.opt.timestep >= .36:
            reason = 'timeout'
        if self.report is not None:
            self.report.update(outcome=reason or self.control.phase, alignment=self.control.aligned,
                               stable_ms=round(self.control.stable_s*1000, 2))
        return reason
