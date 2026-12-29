"""Visual-only finishes for a fresh, absolute-path dual.xml tree. Units: metres."""
from pathlib import Path
from xml.etree.ElementTree import Element, SubElement

from .workcell import decor


_MAPS = Path(__file__).resolve().parents[1] / 'assets' / 'interiors'
# Orient the local XY texture plane vertically, with +Z pointing into the room.
_FRONT = '0 1 0 0 0 1'   # +X: across the aisle from the head camera
_SIDE = '-1 0 0 0 0 1'   # +Y: behind the workcell in the side camera
_END = '0 -1 0 0 0 1'    # -X: return wall


class _Room:
    def __init__(self, root):
        self.world = root.find('worldbody')
        self.assets = root.find('asset')

    def finish(self, name, rgb=(255, 255, 255), texture=None, repeat='1 1', *,
               specular=.08, emission=0):
        name = 'interior_' + name
        color = ' '.join(f'{v/255:.4f}' for v in rgb)
        mat = SubElement(self.assets, 'material', name=name, rgba=color + ' 1',
                         specular=str(specular), shininess='.28', emission=str(emission))
        if texture:
            if texture != 'maple':
                path = _MAPS / (texture + '.png')
                texture = 'interior_' + texture
                SubElement(self.assets, 'texture', name=texture, type='2d', file=path.as_posix())
            mat.set('texture', texture)
            mat.set('texrepeat', repeat)
        return name

    def part(self, name, pos, size, material, shape='box', **attrs):
        # Direct world geoms only: no bodies, inertia, joints or contacts.
        decor(self.world, 'interior_' + name, pos, size, material, shape, **attrs)

    def surfaces(self, top, edge, floor, wall, trim):
        # Only address the studio's own names; a task may also have e.g. rails.
        finishes = {'table': top, 'room_floor': floor, 'apron': trim}
        for sign in (-1, 1):
            for axis in (0, 1):
                finishes[f'wall_{axis}_{sign}'] = wall
                finishes[f'skirting_{axis}_{sign}'] = trim
                finishes[f'rail_{axis}_{sign}'] = trim
            for end in (-1, 1):
                finishes[f'leg{end}_{sign}'] = trim
        for geom in self.world.findall('geom'):
            name = geom.get('name')
            if name in finishes:
                geom.set('material', finishes[name])
        # A rebated reveal under the original 44 mm slab, inside its footprint.
        self.part('edge', (0, 0, -.048), (.428, .508, .004), edge)


def _kitchen(r):
    quartz = r.finish('stone', texture='quartz', specular=.16)
    tile = r.finish('tile', texture='metro', repeat='3 2', specular=.18, emission=.08)
    porcelain = r.finish('porcelain', texture='octagon')
    sage = r.finish('sage', (135, 184, 164), 'shaker', emission=.12)
    pine = r.finish('pine', (45, 75, 70))
    brass = r.finish('brass', (223, 159, 79), specular=.39, emission=.11)
    enamel = r.finish('enamel', (245, 239, 213), specular=.22)
    r.surfaces(quartz, brass, porcelain, enamel, pine)
    p = r.part

    # The head view only catches the low drawers and the recessed toe kick.
    p('kick', (-1.56, 0, -.69), (.195, 1.40, .05), 'graphite')
    p('case', (-1.61, 0, -.27), (.29, 1.40, .37), pine)
    for i in range(-2, 3):
        y = .56 * i
        p(f'front{i}', (-1.31, y, -.52), (.276, .118, .01), sage, xyaxes=_FRONT)
        p(f'pull{i}', (-1.264, y, -.474), (.009, .102), brass, 'cylinder', xyaxes=_SIDE)
        for s in (-1, 1):
            p(f'pin{i}_{s}', (-1.282, y+s*.079, -.474), (.018, .007, .007), brass)

    # Tiled return, stone counter and a row of matching recessed doors.
    p('splash', (.82, -1.93, .34), (1.12, .374, .012), tile, xyaxes=_SIDE)
    p('return', (1.93, -1.05, .34), (1.12, .374, .012), tile, xyaxes=_END)
    p('base', (.73, -1.70, -.35), (1.22, .23, .38), pine)
    p('base_return', (1.73, -.71, -.35), (.2, .76, .38), pine)
    p('end_top', (1.71, -.685, .047), (.24, .735, .017), quartz)
    p('counter', (.73, -1.69, .047), (1.22, .27, .017), quartz)
    p('counter_lip', (.73, -1.443, .027), (1.22, .012, .004), brass)
    for i in range(3):
        x = .16 + .53 * i
        p(f'door{i}', (x, -1.46, -.121), (.261, .139, .01), sage, xyaxes=_SIDE)
        p(f'knob{i}', (x, -1.431, -.068), (.091, .019, .009), brass)

    # Copper and enamel pans hang in front of the backsplash, not on the bench.
    copper = r.finish('copper', (208, 109, 60), specular=.4)
    brushed = r.finish('brushed', (224, 212, 190), 'brushed', specular=.23)
    p('rack', (.89, -1.865, .464), (.009, .98), brass, 'cylinder', xyaxes=_FRONT)
    for i, (x, radius, finish) in enumerate(((.425, .104, copper), (.639, .077, pine))):
        z = .274 + i * .023
        p(f'stem{i}', (x, -1.84, .399), (.014, .012, .084), 'graphite')
        p(f'rivet{i}', (x, -1.824, .464), (.006, .007), brass, 'cylinder', xyaxes=_SIDE)
        for j, (y, scale, mat) in enumerate(((-1.849, 1, finish), (-1.82, .84, 'graphite'),
                                              (-1.815, .795, brushed))):
            p(f'pan{i}_{j}', (x, y, z), (radius*scale, .028 if not j else .003),
              mat, 'cylinder', xyaxes=_SIDE)

    for i, h in enumerate((.154, .113, .086)):
        x = .99 + i * .127
        p(f'jar{i}', (x, -1.636, .064+h/2), (.054, h/2), enamel, 'cylinder')
        p(f'lid{i}', (x, -1.636, .074+h), (.056, .01), 'maple', 'cylinder')
        p(f'cap{i}', (x, -1.636, .091+h), (.013, .007), brass, 'cylinder')


def _pantry(r):
    walnut = r.finish('walnut', texture='walnut')
    oak = r.finish('oak', texture='parquet')
    frame = r.finish('frame', (138, 93, 65), 'maple', '1 2', emission=.10)
    slats = r.finish('slats', (212, 151, 92), 'tambour', emission=.16)
    backing = r.finish('backing', (116, 79, 58))
    lining = r.finish('lining', (231, 210, 174), 'maple', '2 1', emission=.12)
    brass = r.finish('brass', (238, 189, 103), specular=.48, emission=.17)
    stoneware = r.finish('stoneware', (248, 235, 210), specular=.20)
    r.surfaces(walnut, brass, oak, stoneware, frame)
    p = r.part

    # A low, footed credenza across the aisle. Ribbed doors are a single
    # textured panel each, rather than dozens of individual wood strips.
    p('case', (-1.58, 0, -.24), (.30, 1.32, .37), frame)
    p('sill', (-1.545, 0, -.612), (.284, 1.32, .012), backing)
    for i in range(4):
        y = (i-1.5)*.65
        p(f'front{i}', (-1.27, y, -.394), (.318, .198, .01), slats, xyaxes=_FRONT)
        p(f'button{i}', (-1.241, y+(-1)**i*.254, -.461), (.021, .021),
          brass, 'cylinder', xyaxes=_FRONT)
    for i in (-1, 0, 1):
        p(f'foot{i}', (-1.36, i*1.20, -.673), (.042, .062), frame, 'cylinder')
        p(f'shoe{i}', (-1.36, i*1.20, -.725), (.043, .015), brass, 'cylinder')

    # Open hutch, contrasting back, overhanging shelves and thin brass nosing.
    p('back', (.79, -1.90, .32), (1.13, .48, .03), lining, xyaxes=_SIDE)
    p('base', (.79, -1.73, -.36), (1.13, .236, .38), frame)
    for i in range(4):
        x = .53*i
        p(f'door{i}', (x, -1.484, -.172), (.257, .18, .01), slats, xyaxes=_SIDE)
        p(f'pull{i}', (x, -1.458, -.073), (.02, .021), brass, 'cylinder', xyaxes=_SIDE)
    for i, z in enumerate((.03, .379)):
        p(f'shelf{i}', (.79, -1.672, z), (1.13, .237, .017), frame)
        p(f'lip{i}', (.79, -1.434, z), (1.13, .002, .003), brass)
    for i, x in enumerate((.937, 1.476)):
        p(f'divider{i}', (x, -1.686, .36), (.017, .203, .34), frame)
    p('cupboard', (1.207, -1.468, .337), (.245, .29, .012), slats, xyaxes=_SIDE)
    p('bar', (1.02, -1.437, .243), (.011, .02, .069), brass)
    p('return', (1.76, -.87, .13), (1.04, .57, .12), frame, xyaxes=_END)
    for i in range(3):
        p(f'end{i}', (1.63, -.624-i*.422, .224), (.2, .34, .01), slats, xyaxes=_END)

    # Glazed bud vase, a few olive leaves, and a stack of dinner plates.
    celadon = r.finish('celadon', (57, 129, 120), specular=.35, emission=.12)
    leaf = r.finish('leaf', (99, 134, 68))
    deep = r.finish('deep', (40, 88, 61))
    p('foot', (.39, -1.64, .054), (.044, .007), brass, 'cylinder')
    p('vase', (.39, -1.64, .113), (.071, .071, .071), celadon, 'ellipsoid')
    p('neck', (.39, -1.64, .18), (.029, .036), celadon, 'cylinder')
    p('rim', (.39, -1.64, .214), (.034, .005), brass, 'cylinder')
    for i, tilt in enumerate((-.55, .42)):
        p(f'stem{i}', (.39+tilt*.051, -1.64, .263), (.0035, .064),
          deep, 'cylinder', euler=f'0 {tilt} 0')
        for j, (dx, z, angle) in enumerate(((.108, .26, 1.25), (.077, .315, .16), (.164, .32, .95))):
            p(f'leaf{i}_{j}', (.39+tilt*dx, -1.64, z), (.016, .009, .041),
              leaf if j == i else deep, 'ellipsoid', euler=f'0 {angle*tilt*2} 0')
    for i in range(2):
        z = .056 + .026*i
        p(f'plate{i}', (.661, -1.64, z), (.094, .009), stoneware, 'cylinder')
        p(f'plate_rim{i}', (.661, -1.64, z+.012), (.112, .005), celadon, 'cylinder')
    p('bowl', (.661, -1.64, .146), (.088, .088, .055), stoneware, 'ellipsoid')
    p('bowl_rim', (.661, -1.64, .183), (.091, .019), stoneware, 'cylinder')
    for i, mat in enumerate((celadon, stoneware, backing, stoneware)):
        h = .102 + i%3*.017
        p(f'book{i}', (.72-i*.049, -1.69, .396+h/2), (.023, .09, h/2), mat)
        p(f'band{i}', (.72-i*.049, -1.598, .437), (.022, .003, .004), brass)


def _workshop(r):
    mat = r.finish('mat', texture='cutting_mat', specular=.025)
    steel = r.finish('steel', (63, 79, 96), specular=.21)
    red = r.finish('red', (205, 57, 43), specular=.27, emission=.10)
    enamel = r.finish('enamel', texture='toolbox', specular=.20, emission=.10)
    yellow = r.finish('yellow', (245, 169, 44), emission=.12)
    board = r.finish('board', texture='pegboard', repeat='52 20', emission=.08)
    concrete = r.finish('concrete', texture='concrete')
    r.surfaces(mat, yellow, concrete, steel, 'graphite')
    p = r.part

    # Rolling tool chests: recessed black channels and aluminium pull rails.
    for i in (-1, 1):
        y = .672*i
        p(f'case{i}', (-1.645, y, -.24), (.282, .57, .35), steel)
        p(f'front{i}', (-1.35, y, -.509), (.552, .076, .013), enamel, xyaxes=_FRONT)
        p(f'pull{i}', (-1.327, y, -.469), (.011, .46, .009), 'extrusion')
        for s in (-1, 1):
            p(f'caster{i}_{s}', (-1.428, y+.46*s, -.664), (.076, .026),
              'rubber', 'cylinder', xyaxes=_FRONT)
            p(f'hub{i}_{s}', (-1.40, y+.46*s, -.664), (.032, .004),
              'alloy', 'cylinder', xyaxes=_FRONT)

    # Pegboard and exposed uprights behind a steel bench.
    p('board', (.8, -1.894, .35), (1.144, .44, .02), board, xyaxes=_SIDE)
    p('return', (1.90, -1.02, .35), (1.144, .44, .02), board, xyaxes=_END)
    for i, x in enumerate((1.04, 1.846)):
        p(f'rail{i}', (x, -1.852, .374), (.019, .024, .38), steel)
    p('base', (.81, -1.694, -.327), (1.14, .21, .36), steel)
    p('counter', (.81, -1.664, .038), (1.14, .248, .022), 'alloy')
    p('line', (.81, -1.415, .034), (1.14, .002, .006), yellow)
    for i in range(3):
        x = .286 + i*.649
        for j in range(2):
            z = -.069 - j*.182
            p(f'tray{i}_{j}', (x, -1.466, z), (.314, .083, .018), enamel, xyaxes=_SIDE)
            p(f'handle{i}_{j}', (x, -1.435, z+.043), (.262, .016, .012), 'extrusion')

    # A hanging mallet, a rack of drivers and two rows of parts bins.
    p('shaft', (.423, -1.81, .318), (.014, .015, .074), yellow)
    p('grip', (.423, -1.81, .191), (.021, .066), 'graphite', 'cylinder')
    p('ferrule', (.423, -1.81, .13), (.022, .005), yellow, 'cylinder')
    p('mallet', (.423, -1.81, .409), (.039, .087), steel, 'cylinder', xyaxes=_FRONT)
    for i in (-1, 1):
        p(f'face{i}', (.423+i*.092, -1.81, .409), (.041, .013),
          'alloy', 'cylinder', xyaxes=_FRONT)
        p(f'hook{i}', (.423+i*.043, -1.816, .367), (.009, .065), 'extrusion',
          'cylinder', xyaxes=_SIDE)
    p('rack', (.681, -1.81, .326), (.135, .066, .014), steel)
    for i in range(3):
        x = .6 + .081*i
        p(f'driver{i}', (x, -1.788, .4), (.023, .061),
          red if i < 2 else yellow, 'cylinder')
        p(f'collar{i}', (x, -1.788, .347), (.025, .011), 'graphite', 'cylinder')
        p(f'tip{i}', (x, -1.788, .244), (.008, .086), 'graphite', 'cylinder')
    blue = r.finish('bins', texture='parts_bin')
    for i in range(3):
        x = 1.202 + i * .222
        for j in range(2):
            z = .166 + j * .196
            p(f'bin{i}_{j}', (x, -1.779, z), (.103, .069, .095), blue, xyaxes=_SIDE)


def add_interior(root: Element, style: str) -> None:
    """Dress one dual.xml in place without changing the working volume or rig."""
    builders = {'kitchen': _kitchen, 'pantry': _pantry, 'workshop': _workshop}
    if style not in builders:
        raise ValueError(f'Unknown interior style: {style!r}')
    builders[style](_Room(root))
