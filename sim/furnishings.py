"""Passive, collidable workpieces and furniture. Local dimensions below in mm.

All movable pieces use their own inertia and contacts. Thin inlays are purely
visual. This module only assembles reset-time assets, never robot motions.
"""
from math import radians
from xml.etree.ElementTree import SubElement as add

from shared.objects import WORK_ITEMS
from .safety import Surface
from .workcell import decor


def _m(values):
    return tuple(v * .001 for v in values)


def _vec(values):
    return ' '.join(f'{v:.7g}' for v in _m(values))


def _solid(parent, name, pos, half, mat, *, grams=None, **attrs):
    if grams is not None:
        attrs.update(mass=str(grams/1000), condim='4', friction='1.05 .01 .002',
                     solref='.005 1', solimp='.94 .99 .001')
    return add(parent, 'geom', name=name, type='box' if len(half) == 3 else 'cylinder',
               pos=_vec(pos), size=_vec(half), material=mat, **attrs)


def _inlay(parent, name, pos, half, mat, **attrs):
    return decor(parent, name, _m(pos), _m(half), mat,
                 'box' if len(half) == 3 else 'cylinder', **attrs)


def _loose(world, items, name, z):
    _, x, y = items[name]
    body = add(world, 'body', name=name, pos=f'{x} {y} {z/1000}', user=str(Surface.PAYLOAD))
    add(body, 'freejoint', name=name+'_free')
    return body


def _dish(world, name, x, y, radius, height, mat, rim):
    _solid(world, name, (x, y, height/2), (radius, height/2), mat)
    _inlay(world, name+'_rim', (x, y, height+.06), (radius-3, .06), rim)
    _inlay(world, name+'_well', (x, y, height+.16), (radius-6, .05), mat)


def _breakfast(root, items, scan):
    world = root.find('worldbody')
    for key, (_, x, y) in items.items():
        scan(root, key, x, y)
    _dish(world, 'coaster', -123, 139, 58, 6, 'jade', 'mark')
    _dish(world, 'plate', -140, -134, 72, 9, 'mark', 'indigo')
    # Fixed cruet rack between place settings. Lifting a cup straight through
    # the centre at rim height really would hit a bottle.
    _solid(world, 'cruet_stand', (-112, 0, 6), (71, 34, 6), 'kraft')
    for i, mat in enumerate(('clay', 'jade')):
        x = -145 + i*66
        _solid(world, f'cruet{i}', (x, 0, 53), (22, 41), mat)
        _solid(world, f'neck{i}', (x, 0, 103), (12, 9), 'alloy')
        _solid(world, f'stopper{i}', (x, 0, 118), (14, 6), 'maple')
        _inlay(world, f'band{i}', (x, 0, 52), (22.1, 14), 'mark')


def _canister(root, items, scan):
    world = root.find('worldbody')
    _dish(world, 'trivet', -123, 0, 66, 10, 'kraft', 'gold')
    tin = _loose(world, items, 'tea_tin', 32)
    _solid(tin, 'porcelain', (0, 0, 0), (29, 30), 'jade', grams=112)
    _inlay(tin, 'tea_band', (0, 0, -7), (29.1, 9), 'mark')
    _inlay(tin, 'tea_lip', (0, 0, 30.05), (28.5, .06), 'gold')
    _inlay(tin, 'tea_well', (0, 0, 30.16), (25, .06), 'graphite')
    lid = _loose(world, items, 'tea_lid', 8)
    _solid(lid, 'lid_disk', (0, 0, 0), (32, 6), 'maple', grams=36)
    _solid(lid, 'lid_knob', (0, 0, 19), (14, 13), 'clay', grams=16)
    _inlay(lid, 'lid_band', (0, 0, 0), (32.1, 1.4), 'gold')
    _inlay(lid, 'lid_dot', (0, 0, 32.1), (8, .1), 'gold')
    # A raised ledge at the back of the tea station, not a painted target.
    _solid(world, 'tea_shelf', (-244, 0, 17), (34, 211, 17), 'maple')
    for i in range(4):
        y = 159-i*106
        _solid(world, f'caddy{i}', (-244, y, 65), (26, 31), 'jade' if i % 2 else 'clay')
        _solid(world, f'cap{i}', (-244, y, 100), (27, 4), 'gold')


def _drawer(root, items, scan):
    world = root.find('worldbody')
    _solid(world, 'cabinet_back', (-258, 0, 43), (5, 101, 43), 'maple')
    _solid(world, 'cabinet_roof', (-181, 0, 81), (72, 101, 5), 'maple')
    _inlay(world, 'cabinet_edge', (-108.8, 0, 81), (.21, 101, 2), 'gold')
    for side in (-1, 1):
        _solid(world, f'cabinet_side{side}', (-181, 95*side, 38), (72, 6, 38), 'maple')
        _solid(world, f'rail{side}', (-181, 87*side, 24), (71, 2, 7), 'alloy')
    # Side crockery rack, with two stacks of saucers to work around.
    _solid(world, 'dish_rack', (-181, -154, 7), (72, 53, 7), 'maple')
    for i, x in enumerate((-216, -147)):
        for j in range(4-i):
            _solid(world, f'china{i}_{j}', (x, -154, 19+j*10), (32, 5), 'mark')
            _inlay(world, f'glaze{i}_{j}', (x, -154, 21+j*10), (32.05, .8), 'jade')
    # The 2 mm running clearance under the base keeps the drawer off the
    # table. An unactuated prismatic joint represents the telescoping rails.
    tray = add(world, 'body', name='drawer', pos='-.18 0 0')
    add(tray, 'joint', name='runner', type='slide', axis='1 0 0', range='0 .146',
        damping='3.5', frictionloss='.38', solreflimit='.004 1')
    _solid(tray, 'drawer_floor', (0, 0, 6), (70, 83, 4), 'kraft', grams=105)
    _solid(tray, 'drawer_back', (-66, 0, 30), (4, 83, 20), 'maple', grams=26)
    _solid(tray, 'drawer_front', (66, 0, 41), (4, 83, 31), 'ink', grams=40)
    for side in (-1, 1):
        _solid(tray, f'drawer_side{side}', (0, 79*side, 27), (62, 4, 17), 'maple', grams=20)
        _solid(tray, f'pull_bracket{side}', (82, 29*side, 66), (12, 4, 6), 'alloy', grams=6)
        _solid(tray, f'pull_post{side}', (93, 29*side, 86), (4, 4, 15), 'alloy', grams=6)
    # Worksite MJCF body.user[0]=1 marks a pad-only contact surface.
    # The joint, brackets and parent are not contact targets or payloads.
    pull = add(tray, 'body', name='drawer_pull', pos='.093 0 .109', user=str(Surface.PAD_ONLY))
    _solid(pull, 'drawer_grip', (0, 0, 0), (7, 37, 10), 'clay', grams=26)
    _inlay(pull, 'grip_inlay', (0, 0, 10.1), (2, 21, .1), 'gold')
    box = _loose(world, items, 'biscuit_box', 24)
    _solid(box, 'biscuit_carton', (0, 0, 0), (31, 24, 22), 'indigo', grams=93)
    _inlay(box, 'biscuit_label', (0, 0, 22.1), (22, 18, .1), 'mark')
    for side in (-1, 1):
        _inlay(box, f'biscuit{side}', (9*side, 5*side, 22.3), (9, .1), 'gold')


def _shelf(root, items, scan):
    world = root.find('worldbody')
    # The low bay has a slotted roof. There is clearance for the tool, not
    # for the whole spice tub: the wide part has to enter horizontally.
    _solid(world, 'hutch_back', (-248, 0, 61), (6, 210, 61), 'interior_frame')
    for i, y in enumerate((-204, 0, 204)):
        _solid(world, f'upright{i}', (-155, y, 51), (87, 6, 51), 'maple')
    _solid(world, 'upper_shelf', (-155, 102, 60), (87, 96, 6), 'maple')
    _solid(world, 'bottle_mat', (-155, 102, 68), (48, 2), 'mark')
    _inlay(world, 'bottle_ring', (-155, 102, 70.1), (42, .1), 'jade')
    _inlay(world, 'bottle_seat', (-155, 102, 70.3), (38, .1), 'mark')
    _solid(world, 'lower_shelf', (-155, -105, 13), (87, 93, 5), 'maple')
    _inlay(world, 'bay_inlay', (-155, -105, 18.1), (30, 47, .1), 'kraft')
    for side in (-1, 1):
        y = -105+62*side
        _solid(world, f'overhang{side}', (-155, y, 90), (87, 31, 6), 'interior_frame')
        _inlay(world, f'lip{side}', (-67.9, y, 90), (.1, 31, 2), 'gold')
    bottle = _loose(world, items, 'olive_bottle', 39)
    _solid(bottle, 'olive_glass', (0, 0, 0), (25, 37), 'jade', grams=128)
    _solid(bottle, 'bottle_neck', (0, 0, 48), (12, 11), 'jade', grams=19)
    _solid(bottle, 'bottle_cork', (0, 0, 64), (13, 5), 'gold', grams=6)
    _inlay(bottle, 'bottle_label', (0, 0, -2), (25.1, 17), 'mark')
    _inlay(bottle, 'bottle_trim', (0, 0, 11), (25.2, 2), 'gold')
    tub = _loose(world, items, 'spice_tub', 24)
    _solid(tub, 'spices', (0, 0, 0), (19, 40, 22), 'clay', grams=94)
    _solid(tub, 'spice_grip', (0, 0, 38), (19, 17, 16), 'gold', grams=21)
    _inlay(tub, 'spice_lid', (0, 0, 16), (19.1, 40.1, 4), 'maple')
    _inlay(tub, 'spice_stripe', (0, 0, 54.1), (4, 15, .1), 'clay')


def _bridge(root, items, scan):
    world = root.find('worldbody')
    _solid(world, 'fixture', (-154, 0, 3), (52, 99, 3), 'graphite')
    for name, y, color in (('pier_a', 51, 'jade'), ('pier_b', -51, 'indigo')):
        _solid(world, name+'_seat', (-154, y, 8), (28, 28, 2), color)
        _inlay(world, name+'_mark', (-154, y, 10.1), (21, 21, .1), 'mark')
        pole = _loose(world, items, name, 34)
        _solid(pole, name+'_post', (0, 0, 0), (21, 21, 32), color, grams=121)
        _inlay(pole, name+'_collar', (0, 0, -25), (21.1, 21.1, 3), 'alloy')
        _inlay(pole, name+'_head', (0, 0, 32.1), (13, 13, .1), 'mark')
        for x in (-190, -118):
            _inlay(world, f'bolt_{name}_{x}', (x, y, 6.2), (4.5, .2), 'alloy')
    bar = _loose(world, items, 'crossbar', 18)
    _solid(bar, 'beam', (0, 0, 0), (74, 16, 16), 'gold', grams=91)
    for side in (-1, 1):
        _inlay(bar, f'stripe{side}', (54*side, 0, 0), (4, 16.1, 16.1), 'ink')
    # A fixed toolbox with raised handles, outside the assembly jig.
    _solid(world, 'tool_chest', (-203, -180, 26), (52, 53, 26), 'clay')
    _solid(world, 'tool_top', (-203, -180, 55), (53, 54, 3), 'ink')
    for i in (-1, 1):
        _solid(world, f'tool_ear{i}', (-203, -180+i*32, 68), (5, 4, 10), 'alloy')
    _solid(world, 'tool_handle', (-203, -180, 83), (7, 36, 5), 'graphite')


def _keying(root, items, scan):
    world = root.find('worldbody')
    for name, y, yaw, color in (('insert_a', 112, 45, 'clay'), ('insert_b', -112, -45, 'jade')):
        seat = add(world, 'body', name=name+'_jig', pos=_vec((-161, y, 0)),
                   euler=f'0 0 {radians(yaw)}')
        _solid(seat, name+'_foot', (0, 0, 4), (48, 34, 4), 'ink')
        _solid(seat, name+'_slot', (0, 0, 9), (34, 21, 1), color)
        for i in (-1, 1):
            _solid(seat, f'{name}_end{i}', (40*i, 0, 18), (6, 33, 10), 'alloy')
            _solid(seat, f'{name}_side{i}', (0, 27*i, 18), (34, 6, 10), 'alloy')
            _inlay(seat, f'{name}_line{i}', (0, 27*i, 28.1), (31, 3, .1), color)
        piece = _loose(world, items, name, 13)
        _solid(piece, name+'_key', (0, 0, 0), (28, 16, 11), color, grams=85)
        _solid(piece, name+'_boss', (0, 0, 25), (19, 13, 14), color, grams=28)
        _inlay(piece, name+'_axis', (0, 0, 39.1), (13, 2, .1), 'mark')
    _solid(world, 'parts_bin', (-130, 0, 12), (81, 24, 12), 'graphite')
    for i in range(4):
        _solid(world, f'spacer{i}', (-184+36*i, 0, 34), (13, 10), 'alloy')
        _inlay(world, f'spacer_core{i}', (-184+36*i, 0, 44.1), (7, .1), 'ink')


def add_worksite(root, scene, scan):
    root.find('visual/quality').set('numslices', '24')
    world = root.find('worldbody')
    for g in world.findall('geom'):
        if g.get('name', '').startswith('corner'):
            world.remove(g)  # no handover stencil under furniture
    asset = root.find('asset')
    for name, rgb in {'jade': '.035 .52 .42', 'clay': '.88 .225 .075', 'gold': '.94 .65 .19',
                      'indigo': '.075 .27 .72', 'ink': '.12 .18 .23'}.items():
        add(asset, 'material', name=name, rgba=rgb+' 1', specular='.2', shininess='.34')
    builders = {'kitchen_breakfast': _breakfast, 'kitchen_canister': _canister,
                'pantry_drawer': _drawer, 'pantry_shelf': _shelf,
                'workshop_bridge': _bridge, 'workshop_keying': _keying}
    builders[scene](root, WORK_ITEMS[scene], scan)
