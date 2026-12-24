"""Offline visual assets and MJCF for the workcell. Dimensions are in metres."""
from xml.etree.ElementTree import SubElement as add

import numpy as np
from PIL import Image
from scipy.ndimage import gaussian_filter, map_coordinates

BASE_X = .24
HEAD = np.array([BASE_X - .05, 0., .60])
PITCH = np.deg2rad(55)


def _vec(xyz):
    return ' '.join(f'{v:.10g}' for v in xyz)


def textures(folder):
    """Generate maple veneer and kraft paper once, not during simulation."""
    rng = np.random.default_rng(510)
    y, x = np.indices((1024, 1024), dtype=float)

    def noise(sy, sx):
        field = gaussian_filter(rng.standard_normal(x.shape), (sy, sx), mode='wrap')
        return field / field.std()

    def save(name, base, grain):
        rgb = np.array(base) + grain[..., None] * [1., 1.08, 1.18]
        Image.fromarray(np.clip(rgb, 0, 255).astype('uint8')).save(folder / name)

    warp = y + 5 * noise(48, 100) + 1.2 * noise(12, 65)
    fibre = 3.5 * noise(.6, 13) + 4 * noise(4, 60) + 2.8 * noise(18, 85)
    rings = (1 + np.cos(.31 * warp + noise(14, 70))) ** 3
    grain = map_coordinates(fibre, (warp, x), order=1, mode='wrap') - 1.3 * rings
    save('maple.png', [212, 180, 139], (1.22 * grain + rng.normal(0, 2, x.shape)).T)
    pulp = 3 * noise(7, 7) + rng.normal(0, 8, x.shape) + 3 * np.sin(x * np.pi / 12)
    save('kraft.png', [183, 134, 86], pulp[:256, :256])


def materials(asset):
    add(asset, 'texture', type='skybox', builtin='gradient', rgb1='.78 .85 .93',
        rgb2='.96 .97 .98', width='256', height='1536')
    for name, kind in [('maple', '2d'), ('kraft', 'cube')]:
        add(asset, 'texture', name=name, type=kind, file=name+'.png')
        add(asset, 'material', name=name, texture=name, specular='.08', shininess='.20',
            roughness='.76', texrepeat='1 1')
    for name, color, specular, shine in [
        ('graphite', '.16 .175 .195', '.33', '.32'), ('rubber', '.085 .095 .11', '.08', '.16'),
        ('alloy', '.55 .59 .64', '.48', '.42'), ('extrusion', '.72 .75 .79', '.35', '.36'),
        ('left_id', '.02 .41 .94', '.1', '.3'), ('right_id', '.01 .71 .39', '.1', '.3'),
        ('orange', '1 .30 .028', '.12', '.27'), ('mark', '.99 .96 .88', '.03', '.14'),
        ('trim', '.45 .50 .56', '.08', '.2'), ('plaster', '.92 .94 .97', '.02', '.1'),
        ('linoleum', '.62 .67 .73', '.06', '.12'), 
    ]:
        add(asset, 'material', name=name, rgba=color+' 1', specular=specular, shininess=shine,
            emission='.26' if name == 'plaster' else '0')


def decor(parent, name, pos, size, material, shape='box', **attrs):
    return add(parent, 'geom', type=shape, name=name, pos=_vec(pos), size=_vec(size),
               material=material, contype='0', conaffinity='0', mass='0', **attrs)


def _camera(world, name, pos, direction, **intrinsics):
    forward = direction / np.linalg.norm(direction)
    right = np.cross(forward, [0, 0, 1])
    right /= np.linalg.norm(right)
    up = np.cross(right, forward)
    add(world, 'camera', name=name, pos=_vec(pos), xyaxes=_vec([*right, *up]), **intrinsics)


def studio(root):
    materials(root.find('asset'))
    world = root.find('worldbody')
    # One shadow map, two grazing fills. Keep the shadow frustum local to the bench.
    for name, pos, rgb, spec in [
        ('key', (-.41, .48, 1.18), '.57 .55 .52', '.55 .54 .52'),
        ('fill', (.72, -.88, .66), '.24 .26 .31', '.35 .36 .39'),
        ('rim', (.2, 1., .48), '.14 .14 .15', '.25 .25 .25'),
    ]:
        add(world, 'light', name=name, type='directional', pos=_vec(pos), dir=_vec(-np.array(pos)),
            diffuse=rgb, specular=spec, castshadow='true' if name == 'key' else 'false')
    # Shift the principal point up to frame the work area without tilting the bracket.
    _camera(world, 'head_overview', HEAD, np.array([-np.cos(PITCH), 0, -np.sin(PITCH)]),
            sensorsize='6.4 4.8', resolution='640 480', focalpixel='380 380', principalpixel='0 95')
    side = np.array([-.72, .95, .36])
    _camera(world, 'table_side', side, np.array([0, 0, .144]) - side, fovy='27')
    add(world, 'geom', type='box', name='table', pos='0 0 -.022', size='.43 .51 .022', material='maple')
    decor(world, 'apron', (0, 0, -.052), (.413, .493, .01), 'graphite')
    for i in (-1, 1):
        for j in (-1, 1):
            decor(world, f'leg{i}_{j}', (i*.38, j*.46, -.401), (.025,.025,.339), 'extrusion')
            for k, (x, y, sx, sy) in enumerate([(.035, .027, .001, .009), (.027, .035, .009, .001)]):
                decor(world, f'corner{i}_{j}_{k}', (i*x, j*y, .00009), (sx, sy, .00009), 'mark')
    decor(world, 'room_floor', (0,0,-.76), (2.4,2.4,.02), 'linoleum')
    for axis in range(2):
        for sign in (-1, 1):
            def panel(tag, a, b, z, da, db, dz, mat):
                pos, size = (a,b,z), (da,db,dz)
                if axis:
                    pos, size = (b,a,z), (db,da,dz)
                decor(world, f'{tag}_{axis}_{sign}', pos, size, mat)
            panel('wall', 2*sign,0,.51, .02,2,1.25,'plaster')
            panel('skirting', 1.975*sign,0,-.68, .005,2,.06,'trim')
            panel('rail', 1.975*sign,0,.16, .005,2,.018,'extrusion')
            for i in (-1,0,1):
                panel(f'joint{i}',1.979*sign,i,.51, .001,.003,1.18,'extrusion')
    # The optical centre is on the front face, not inside the camera shell.
    decor(world, 'post_foot', (BASE_X,0,.005), (.045,.043,.005), 'alloy')
    decor(world, 'post', (BASE_X,0,.32), (.016,.016,.31), 'extrusion')
    for s in (-1,1):
        decor(world, f'tslot_x{s}', (BASE_X+s*.0161,0,.32), (.0002,.0025,.31), 'graphite')
        decor(world, f'tslot_y{s}', (BASE_X,s*.0161,.32), (.0025,.0002,.31), 'graphite')
        for t in (-1,1):
            decor(world, f'bolt{s}_{t}', (BASE_X+s*.033,t*.031,.011), (.0038,.001), 'graphite','cylinder')
    decor(world, 'bracket', (BASE_X-.022,0,.637), (.038,.023,.007), 'alloy')
    back = np.array([np.cos(PITCH),0,np.sin(PITCH)])
    rotation = _vec([0, np.pi/2-PITCH, 0])
    decor(world, 'housing', HEAD+.022*back, (.013,.031,.012), 'graphite', euler=rotation)
    decor(world, 'lens', HEAD+.005*back, (.010,.005), 'rubber', 'cylinder', euler=rotation)
