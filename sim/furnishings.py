"""Passive, collidable workpieces and furniture. Local dimensions below in mm.

All movable pieces use their own inertia and contacts. Thin inlays are purely
visual. This module only assembles reset-time assets, never robot motions.
"""
from xml.etree.ElementTree import SubElement as add

from shared.objects import WORK_ITEMS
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
    body = add(world, 'body', name=name, pos=f'{x} {y} {z/1000}')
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


def add_worksite(root, scene, scan):
    root.find('visual/quality').set('numslices', '24')
    asset = root.find('asset')
    for name, rgb in {'jade': '.035 .52 .42', 'clay': '.88 .225 .075', 'gold': '.94 .65 .19',
                      'indigo': '.075 .27 .72', 'ink': '.12 .18 .23'}.items():
        add(asset, 'material', name=name, rgba=rgb+' 1', specular='.2', shininess='.34')
    builders = {'kitchen_breakfast': _breakfast, 'kitchen_canister': _canister}
    builders[scene](root, WORK_ITEMS[scene], scan)
