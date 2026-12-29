"""Private, view-dependent draw lists for the live MJPEG feeds only."""
from copy import copy

import mujoco as mj
import numpy as np

# Older bindings expose only the full position pass. The stream needs all
# kinematics (including geoms, tendons, cameras and lights), not constraints.
_update_poses = getattr(mj, 'mj_fwdKinematics', mj.mj_fwdPosition)


class StreamScene:
    """Keep the expensive model and MjData allocations off the per-frame path.

    Only rigid poses drive this project's visuals. The renderer owns its own
    model because changing visibility on the physics or RGB-D model would
    also change the agent's observations. Mesh and material IDs are identical
    to those in the shared GL context. No cache of pixels or camera poses.
    """

    def __init__(self, source):
        self.model = m = copy(source)
        self.data = mj.MjData(m)
        self.groups = m.geom_group.copy()
        self.options = mj.MjvOption()
        self.hidden_group = int(np.flatnonzero(self.options.geomgroup == 0)[0])
        self.bounded = np.isin(m.geom_type, [mj.mjtGeom.mjGEOM_BOX, mj.mjtGeom.mjGEOM_MESH,
                                            mj.mjtGeom.mjGEOM_SPHERE, mj.mjtGeom.mjGEOM_CAPSULE,
                                            mj.mjtGeom.mjGEOM_CYLINDER, mj.mjtGeom.mjGEOM_ELLIPSOID])
        self.lights = np.flatnonzero(m.light_castshadow & m.light_active)
        fixed = mj.mjtCamLight.mjCAMLIGHT_FIXED
        self._fixed_cameras = (m.cam_bodyid == 0) & (m.cam_mode == fixed)
        self._fixed_shadows = np.all((m.light_bodyid[self.lights] == 0) & (m.light_mode[self.lights] == fixed))
        self._world = m.geom_bodyid == 0
        self._draw_lists = {}
        self.cam = mj.MjvCamera()
        self.cam.type = mj.mjtCamera.mjCAMERA_FIXED

    def update(self, scene, camera, snapshot, *, shadows):
        m, d = self.model, self.data
        d.time, d.qpos[:], d.mocap_pos[:], d.mocap_quat[:] = snapshot
        _update_poses(m, d)
        cam_id = self.cam.fixedcamid = m.cam(camera).id
        key = cam_id, shadows
        groups = self._draw_lists.get(key)
        if groups is None:
            mj.mjv_updateCamera(m, d, self.cam, scene)
            hidden = self._outside(scene.camera, shadows)
            fixed = self._fixed_cameras[cam_id] and (not shadows or self._fixed_shadows)
            if fixed:
                # Only world decor can stay hidden. A body outside the view
                # on frame one may later enter it or cast a visible shadow.
                hidden &= self._world
            m.geom_group[:] = self.groups
            m.geom_group[hidden] = self.hidden_group
            if fixed:
                self._draw_lists[key] = m.geom_group.copy()
        else:
            m.geom_group[:] = groups
        mj.mjv_updateScene(m, d, self.options, None, self.cam, mj.mjtCatBit.mjCAT_ALL, scene)

    def _outside(self, eyes, shadows):
        """Conservative OBB/frustum test in the displayed, asymmetric camera."""
        m, d = self.model, self.data
        left, right = eyes
        if left.orthographic:
            return np.zeros(m.ngeom, bool)
        origin = (left.pos+right.pos)*.5
        up, forward = left.up, left.forward
        side = np.cross(forward, up)
        center = (left.frustum_center+right.frustum_center)*.5
        height = left.frustum_top-left.frustum_bottom
        half = height*(640/480)*.5
        near, pad = left.frustum_near, height*(2/480)
        planes = np.array([side*near + (half-center+pad)*forward, -side*near + (half+center+pad)*forward,
                           up*near + (pad-left.frustum_bottom)*forward, -up*near + (pad+left.frustum_top)*forward])
        rot = d.geom_xmat.reshape(-1, 3, 3)
        mid = d.geom_xpos + np.einsum('ijk,ik->ij', rot, m.geom_aabb[:, :3])
        radius = (abs(planes @ rot)*m.geom_aabb[:, None, 3:]).sum(axis=2)
        outside = (mid-origin) @ planes.T + radius < -1e-6
        hidden = self.bounded & outside.any(axis=1)
        if shadows:
            # Off-screen links may still cast shadows on the work surface.
            # Cull only if the entire box lies outside the light's shadow
            # volume or its projection ray cannot enter the view frustum.
            for index in self.lights:
                if m.light_type[index] != mj.mjtLightType.mjLIGHT_DIRECTIONAL:
                    return np.zeros(m.ngeom, bool)
                ray = d.light_xdir[index]
                away = (outside & ((planes @ ray) <= 0)).any(axis=1)
                delta = mid - d.light_xpos[index]
                distance = np.linalg.norm(delta - (delta @ ray)[:, None]*ray, axis=1)
                clip = np.sqrt(2.) * m.vis.map.shadowclip * m.stat.extent
                hidden &= away | (distance > clip+np.linalg.norm(m.geom_aabb[:, 3:], axis=1))
        return hidden
