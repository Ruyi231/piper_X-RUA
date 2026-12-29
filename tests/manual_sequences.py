"""Fixed reset-position fixtures for panel and v1 API tests, never a robot policy."""
from shared.schemas import Scene


def actions(scene: Scene, *, presets: bool = True):
    """Use only UI presets by default. Pass presets=False for shorter HTTP traces."""
    down = ('z-80', 'z-10', 'z-10') if presets else ('z-100',)
    up = ('z80', 'z10', 'z10') if presets else ('z100',)
    if scene == 'gso_bimanual_handover':
        # Contact the sides above the lower ribbon with both pads, not the shanks.
        down = ('z-80', 'z-10') if presets else ('z-90',)
        up = ('z80', 'z10') if presets else ('z90',)
    toward_right = ('y-80', 'y-80', 'y-40') if presets else ('y-100', 'y-100')
    toward_left = ('y80', 'y80', 'y40') if presets else ('y100', 'y100')
    pick = down + ('close',) + up + toward_right
    place = ('z-80' if presets else 'z-60', 'open')
    if scene == 'single_pick_place':
        moves = [('left', pick + place)]
    elif scene in ('bimanual_handover', 'gso_bimanual_handover'):
        moves = [('left', pick + down + ('open',) + up + toward_left),
                 ('right', toward_left + pick + place)]
    else:
        raise ValueError(scene)
    for arm, commands in moves:
        for command in commands:
            if command in ('open', 'close'):
                yield '/api/gripper', dict(arm=arm, action=command)
            else:
                yield '/api/step', dict(arm=arm, mode='translate', axis=command[0], delta=int(command[1:]))
