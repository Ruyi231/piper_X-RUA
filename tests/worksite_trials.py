"""Test-only routes. Never imported by the service, scene builder, or Skill.

Each list entry is an independent segment. Fixtures prove that the actual
hardware model can do the task; they are not a perception success metric.
"""


def pose(arm, x, y, z, yaw=0):
    return dict(type='move_pose', arm=arm, target_xyz_mm=[x, y, z], target_rpy_deg=[0, 0, yaw])


def transfer(arm, source, target, opening, *, lift=160, yaw=0, rotate=0):
    x, y, z = source
    u, v, h = target
    return [dict(type='gripper', arm=arm, action='set', opening_mm=opening),
            pose(arm, x, y, lift, yaw), pose(arm, x, y, z, yaw),
            dict(type='gripper', arm=arm, action='close'),
            pose(arm, x, y, lift, yaw), pose(arm, u, v, lift, yaw+rotate),
            pose(arm, u, v, h, yaw+rotate), dict(type='gripper', arm=arm, action='open'),
            pose(arm, u, v, lift, yaw+rotate)]


ROUTES = {
    'kitchen_breakfast': [
        transfer('left', (21, 110, 41), (-130, 139, 56), 85),
        transfer('right', (10, -140, 36), (-140, -134, 53), 70),
    ],
    'kitchen_canister': [
        transfer('left', (-45, 170, 52), (-123, 0, 68), 77),
        transfer('right', (-50, -175, 29), (-123, 0, 105), 50),
    ],
}
