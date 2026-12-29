"""Passive tabletop mechanisms and read-only, per-physics-step task scoring."""
from math import hypot, pi
from xml.etree.ElementTree import SubElement as add

from .safety import Surface
from .workcell import decor


STATIONS = {
    'push_target': {'puck': '珊瑚红圆盘'},
    'rail_slider': {'slider': '黄色滑块'},
    'button_sequence': {'button_blue': '蓝色按钮', 'button_orange': '橙色按钮'},
}

PUCK_START = (-.065, -.075, .012)
TARGET = (-.065, .075)
PUCK_RADIUS, TARGET_RADIUS = .032, .050
TRAVEL = .128
PRESS, RELEASE = .008, .0015


def _chevron(parent, name, pos, color, *, along_rail=False):
    """Two strokes pointing along +Y (or -X on the rail)."""
    x, y, z = pos
    for s in (-1, 1):
        center = (x, y+s*.006, z) if along_rail else (x+s*.006, y, z)
        angle = (pi/2 if along_rail else 0) - s*pi/4
        decor(parent, f'{name}_{s}', center, (.010, .0025, .0002), color,
              euler=f'0 0 {angle}')


def _push(world):
    # A printed target, not a pocket or an invisible guide. The only support
    # under the free cylinder is the original table, even inside the circle.
    ring = add(world, 'body', name='push_target_ring', pos=f'{TARGET[0]} {TARGET[1]} 0')
    for i, (radius, color) in enumerate(((.061, 'mark'), (.059, 'goal'),
                                         (TARGET_RADIUS, 'mint'), (.012, 'goal'), (.006, 'mark'))):
        decor(ring, f'target_{i}', (0, 0, .0001*i), (radius, .00008), color, 'cylinder')
    for i in range(2):
        _chevron(ring, f'push_arrow{i}', (0, -.100+i*.019, .00025), 'graphite')

    p = add(world, 'body', name='puck', pos=' '.join(map(str, PUCK_START)), user=str(Surface.PAD_AND_TABLE))
    add(p, 'freejoint', name='puck_joint')
    # Override the table's high sliding friction for this low-friction disk.
    add(p, 'geom', name='puck', type='cylinder', size=f'{PUCK_RADIUS} {PUCK_START[2]}',
        mass='.095', material='coral', priority='1', friction='.32 .003 .0001', condim='4')
    decor(p, 'puck_band', (0, 0, -.004), (.0322, .002), 'graphite', 'cylinder')
    decor(p, 'puck_rim', (0, 0, .012), (.027, .0001), 'mark', 'cylinder')
    decor(p, 'puck_face', (0, 0, .0122), (.024, .0001), 'coral', 'cylinder')
    _chevron(p, 'puck_arrow', (0, 0, .0124), 'mark')


def _base(world, name, pos, width, depth):
    base = add(world, 'body', name=name, pos=pos)
    add(base, 'geom', name=name, type='box', size=f'{width} {depth} .008',
        pos='0 0 .008', material='graphite')
    decor(base, name+'_edge', (0, 0, .005), (width+.0002, depth+.0002, .001), 'alloy')
    for i in (-1, 1):
        for j in (-1, 1):
            decor(base, f'{name}_bolt{i}_{j}', (i*(width-.008), j*(depth-.008), .016),
                  (.0035, .0004), 'alloy', 'cylinder')
    return base


def _rail(world):
    base = _base(world, 'rail_base', '-.039 .070 0', .110, .051)
    decor(base, 'finish', (-TRAVEL/2, 0, .0161), (.026, .046, .0001), 'goal')
    decor(base, 'channel', (.029, 0, .0163), (.067, .023, .0001), 'rubber')
    # A check mark in the docking zone disappears under the parked carriage.
    decor(base, 'check_short', (-.059, .008, .0164), (.008, .0025, .0001), 'mark', euler='0 0 -.785')
    decor(base, 'check_long', (-.064, -.005, .0164), (.013, .0025, .0001), 'mark', euler='0 0 .70')
    for s in (-1, 1):
        decor(base, f'guide{s}', (0, s*.019, .017), (.096, .003, .0008), 'alloy')
        for i in range(-4, 5):
            decor(base, f'tick{s}_{i}', (i*TRAVEL/8, s*.039, .0164),
                  (.001, .005 if i % 2 == 0 else .0025, .0001), 'mark')
    for i in range(3):
        _chevron(base, f'rail_arrow{i}', ((i-1)*.024, 0, .0166), 'mint', along_rail=True)

    # The carriage clears the bed by 2 mm. A single passive slide constrains
    # transverse motion; its own end stops and dry friction hold the position.
    s = add(base, 'body', name='slider', pos=f'{TRAVEL/2} 0 .033', user=str(Surface.PAD_AND_TABLE))
    add(s, 'joint', name='slider_joint', type='slide', axis='-1 0 0', range=f'0 {TRAVEL}',
        frictionloss='.35', damping='3', solreflimit='.004 1')
    add(s, 'geom', name='slider', type='box', size='.022 .031 .015', mass='.09', material='sun')
    decor(s, 'grip', (0, 0, .015), (.017, .022, .0001), 'graphite')
    _chevron(s, 'slider_arrow', (0, 0, .0153), 'sun', along_rail=True)


def _buttons(world):
    base = _base(world, 'button_base', '-.045 0 0', .058, .139)
    for i in (-1, 0, 1):
        _chevron(base, f'next{i}', (0, .021*i, .0163), 'mark')
    for index, (color, y) in enumerate((('blue', -.083), ('orange', .083)), start=1):
        name = 'button_'+color
        decor(base, name+'_rim', (0, y, .017), (.043, .001), 'alloy', 'cylinder')
        decor(base, name+'_seat', (0, y, .018), (.038, .001), 'rubber', 'cylinder')
        b = add(base, 'body', name=name, pos=f'0 {y} .040', user=str(Surface.PAD_AND_TABLE))
        # 0.40 N preload balances the cap's weight; the spring and damper
        # alone return it after a press. Full travel leaves the cap above the bed.
        add(b, 'joint', name=name+'_joint', type='slide', axis='0 0 -1', range='0 .012',
            stiffness='200', springref='-.002', damping='4.8', solreflimit='.004 1')
        add(b, 'geom', name=name, type='cylinder', size='.031 .008', mass='.04', material=color)
        decor(b, name+'_stem', (0, 0, -.015), (.024, .007), 'alloy', 'cylinder')
        # White I / II marks remain legible independently of color.
        for j in range(index):
            decor(b, f'{name}_mark{j}', (0, (j-(index-1)/2)*.013, .0081),
                  (.014, .0035, .0002), 'mark')


def add_station(root, scene):
    """Attach exactly one mechanism to the existing robot and studio MJCF."""
    root.find('visual/quality').set('numslices', '32')
    asset = root.find('asset')
    for name, color in (('coral', '.96 .085 .055'), ('goal', '.01 .65 .22'),
                        ('mint', '.61 .97 .73'), ('sun', '1 .65 .015'), ('blue', '.01 .24 .98')):
        add(asset, 'material', name=name, rgba=color+' 1', specular='.18', shininess='.32',
            emission='.18' if name == 'sun' else '0')
    builders = {'push_target': _push, 'rail_slider': _rail, 'button_sequence': _buttons}
    builders[scene](root.find('worldbody'))


class StationMonitor:
    """Read the integrated joint state; never modify or advance the simulation."""

    def __init__(self, scene, model):
        self.scene = scene
        joints = [model.joint(name+'_joint') for name in STATIONS[scene]]
        self._q = [j.qposadr[0] for j in joints]
        self._v = joints[0].dofadr[0]
        if scene == 'push_target':
            self._table = model.geom('table').id
            self._puck = model.geom('puck').id
        self._reset()

    def _reset(self):
        self._time = 0.
        self._since = None
        self._phase = 0
        self._table_approach = False
        self.progress = 0.
        self.success = False

    def update(self, data):
        if data.time < self._time:  # mj_resetDataKeyframe on a reused model
            self._reset()
        self._time = data.time
        if self.scene == 'button_sequence':
            self._buttons(data.qpos[self._q[0]], data.qpos[self._q[1]])
            return

        q, v = self._q[0], self._v
        if self.scene == 'push_target':
            x, y, z, _, qx, qy, _ = data.qpos[q:q+7]
            distance = hypot(x-TARGET[0], y-TARGET[1])
            fraction = 1 - distance/(TARGET[1]-PUCK_START[1])
            inside = distance <= TARGET_RADIUS-PUCK_RADIUS
            # Allow small bounces over solver contact patches, but not a lift
            # and drop. Re-arm by sliding in from outside on the tabletop.
            if z > PUCK_START[2]+.003:
                self._table_approach = False
            elif not inside and abs(z-PUCK_START[2]) < .001:
                self._table_approach = True
            settled = (self._table_approach and inside and abs(z-PUCK_START[2]) < .001
                       and hypot(qx, qy) < .02 and hypot(*data.qvel[v:v+3]) < .006
                       and hypot(*data.qvel[v+3:v+6]) < .15
                       and any(self._puck in pair and self._table in pair for pair in data.contact.geom))
        else:
            fraction = float(data.qpos[q])/TRAVEL
            settled = data.qpos[q] >= TRAVEL-.004 and abs(data.qvel[v]) < .005

        if not settled:
            self._since = None
        elif self._since is None:
            self._since = data.time
        self.success = self._since is not None and data.time-self._since >= .18
        self.progress = 1. if self.success else max(0., min(.99, fraction))

    def _buttons(self, blue, orange):
        # Four ordered edges: blue down, blue up, orange down, orange up.
        # Wrong/overlapping presses disarm the sequence until both return.
        if self._phase < 0:
            if max(blue, orange) <= RELEASE:
                self._phase = 0
        elif self._phase < 4:
            active, other = (blue, orange) if self._phase < 2 else (orange, blue)
            if other >= PRESS or (active >= PRESS and other > RELEASE):
                self._phase = -1
            elif (self._phase % 2 == 0 and active >= PRESS) or (self._phase % 2 and active <= RELEASE):
                self._phase += 1
        self.progress = max(0, self._phase)/4
        self.success = self._phase == 4
