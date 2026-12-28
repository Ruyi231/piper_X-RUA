"""Bounded push/press legs from an observed surface and an Agent-selected TCP goal."""
from dataclasses import dataclass

import numpy as np

from shared.schemas import Waypoint
from .ik_solver import arm_slice, pose
from .perception import VisionError


def stroke(data, arm, action, world):
    """Only waive pad collisions in a small observed patch. Never waive shanks."""
    tip, rotation = pose(data, arm)
    start = tip * 1000
    aim = np.asarray(action.surface_xyz_mm)
    end = np.asarray(action.target_xyz_mm)
    travel = end-start
    fingers = arm_slice(data.model, arm).stop
    gap = (data.qpos[fingers]-data.qpos[fingers+1])*1000
    if gap > 6.1 or rotation.as_matrix()[2, 2] < .995:
        raise VisionError('推按前须收拢空爪至 0–6 mm 并竖直对准', 'GRIPPER_CLEARANCE')
    if len(world.tree.query_ball_point(aim/1000, .008)) < 5:
        raise VisionError('接触面缺少同帧可见深度证据', 'INSUFFICIENT_POINTS')
    if action.type == 'press':
        if (np.linalg.norm(travel[:2]) > 1. or np.linalg.norm(end[:2]-aim[:2]) > 12.
                or not 12. <= start[2]-aim[2] <= 70. or not -4. <= end[2]-aim[2] <= 9.):
            raise VisionError('按压须从可见表面正上方短程下压', 'INVALID_REQUEST')
        release = start
        extent = [.025, .025, .008]
    else:
        distance = np.linalg.norm(travel[:2])
        if not 10 <= distance <= 200 or abs(travel[2]) > 1.:
            raise VisionError('水平推程须在 10–200 mm 内', 'INVALID_REQUEST')
        direction = travel/distance
        along = (aim[:2]-start[:2]) @ direction[:2]
        if (not 8. <= along <= min(distance, 75.) or not -1. <= aim[2]-start[2] <= 14. or
                np.linalg.norm(aim[:2]-start[:2]-along*direction[:2]) > 14.):
            raise VisionError('推程未对准可见接触面', 'INVALID_REQUEST')
        release = end-direction*min(18., distance*.5)
        extent = [.042, .042, .025]
    zone = (aim/1000, np.eye(3), np.array(extent))
    points = [Waypoint(xyz_mm=end), Waypoint(xyz_mm=release)]
    return points, world.guard(data.model, arm, zone)


@dataclass
class TouchGate:
    """Runtime-only driver interlock. The planner never receives body identifiers."""
    surface_mm: tuple
    body: int | None = None
    peak_n: float = 0.
    samples: int = 0
    overload_s: float = 0.
    touching: bool = False

    def sample(self, d, pads, targets):
        import mujoco as mj
        from .safety import reject
        force = 0.
        wrench = np.empty(6)
        for i, pair in enumerate(d.contact.geom):
            if pair[0] in pads:
                other = pair[1]
            elif pair[1] in pads:
                other = pair[0]
            else:
                continue
            body = int(d.model.geom_bodyid[other])
            if body not in targets:
                return reject('接触到非操作表面', 'OBSTACLE_COLLISION')
            if self.body is None:
                if np.linalg.norm(d.contact[i].pos*1000-self.surface_mm) > 47:
                    return reject('首次接触偏离观测区域', 'OBSTACLE_COLLISION')
                self.body = body
            elif self.body != body:
                return reject('接触到第二个物体', 'OBSTACLE_COLLISION')
            mj.mj_contactForce(d.model, d, i, wrench)
            force += abs(float(wrench[0]))
        self.touching = force > .05
        self.samples += int(self.touching)
        self.peak_n = max(self.peak_n, force)
        self.overload_s = self.overload_s + d.model.opt.timestep if force > 12 else 0.
        if not np.isfinite(force) or self.overload_s >= .010:
            return reject('接触过载，停止推按', 'OBSTACLE_COLLISION')
        return None

    def outcome(self):
        from .safety import reject
        if self.samples < 2:
            return reject('没有确认指垫接触', 'CONTACT_MISSED')
        if self.touching:
            return reject('推按后指垫仍未脱离', 'RELEASE_FAILED')
