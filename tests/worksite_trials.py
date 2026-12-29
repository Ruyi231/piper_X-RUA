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


def stroke(arm, start, surface, end, *, retract=23):
    return [dict(type='gripper', arm=arm, action='set', opening_mm=0),
            pose(arm, *start[:2], 175), pose(arm, *start),
            dict(type='move_guarded', arm=arm, surface_xyz_mm=surface, target_xyz_mm=end,
                 force_limit_n=10, contact_radius_mm=36, retract_mm=retract, max_speed_mps=.055)]


ROUTES = {
    'workshop_bridge': [
        transfer('left', (12, 148, 46), (-154, 51, 62), 67),
        transfer('right', (12, -148, 46), (-154, -51, 62), 67),
        transfer('left', (-7, 0, 20), (-154, 0, 100), 58, lift=174, rotate=90),
    ],
    'workshop_keying': [
        transfer('left', (-5, 112, 40), (-161, 112, 54), 49, rotate=45),
        transfer('right', (-5, -112, 40), (-161, -112, 54), 49, rotate=-45),
    ],
    'kitchen_breakfast': [
        transfer('left', (21, 110, 41), (-130, 139, 56), 85),
        transfer('right', (10, -140, 36), (-140, -134, 53), 70),
    ],
    'kitchen_canister': [
        transfer('left', (-45, 170, 52), (-123, 0, 68), 77),
        transfer('right', (-50, -175, 29), (-123, 0, 105), 50),
    ],
    'pantry_drawer': [
        stroke('right', [-123, 0, 113], [-87, 0, 119], [37, 0, 113]),
        transfer('left', (-25, 163, 36), (-36, 0, 53), 68),
        stroke('right', [94, 0, 113], [56, 0, 119], [-66, 0, 113]),
    ],
    'pantry_shelf': [
        transfer('left', (-5, 105, 49), (-155, 102, 127), 70, lift=189),
        [dict(type='gripper', arm='right', action='set', opening_mm=50),
         pose('right', 18, -105, 162, -90), pose('right', 18, -105, 66, -90),
         dict(type='gripper', arm='right', action='close'),
         pose('right', 18, -105, 91, -90), pose('right', -155, -105, 91, -90),
         dict(type='gripper', arm='right', action='open'),
         pose('right', -155, -105, 165, -90)],
    ],
}

# A pixel handpicked on the top of the grip in this test frame. Ask for one
# two-view inspection before using the narrow bay. No recipe in the Skill.
INSPECTIONS = {('pantry_shelf', 1): ('right', (393, 255))}
