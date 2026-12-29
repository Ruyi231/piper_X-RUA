"""Rebuild the small, original surface maps in assets/interiors (offline only)."""
from pathlib import Path

import numpy as np
from PIL import Image


OUT = Path(__file__).resolve().parents[1] / 'assets' / 'interiors'


def _noise(rng, shape, rows, cols):
    field = Image.fromarray(rng.standard_normal((rows, cols)).astype('f'))
    return np.asarray(field.resize(shape[::-1], Image.Resampling.BICUBIC))


def _save(name, rgb, colors=32):
    # Small palettes keep the fine wood/stone grain cheap to store and load.
    image = Image.fromarray(np.clip(rgb, 0, 255).astype('uint8'))
    image.quantize(colors, dither=Image.Dither.NONE).save(OUT / (name + '.png'))


def _slab(pixels):
    # A MuJoCo 2D box map runs along local X, -Y. Distances below are in mm.
    y, x = np.indices((pixels, pixels), dtype='f') + .5
    x, y = (x / pixels - .5) * 860, (y / pixels - .5) * 1020
    return x, y, np.minimum(430 - abs(x), 510 - abs(y))


def _quartz(rng):
    x, y, edge = _slab(512)
    cloud = _noise(rng, x.shape, 12, 10)
    sand = _noise(rng, x.shape, 110, 110)
    warp = 38 * _noise(rng, x.shape, 5, 5) + 7 * cloud + 2 * sand
    grain = rng.standard_normal(x.shape)
    veins = np.zeros_like(x)
    for a, b in [(.52, -335), (.59, 120), (.46, 205), (-.36, 445)]:
        d = abs(x + a * y - b + warp + grain)
        veins += .65 * np.exp(-d / 3) + .35 * np.exp(-d / 22)
    tone = 3 * cloud + 2 * sand + 3 * grain - 33 * (abs(grain) > 2.48)
    tone += 20 * (edge < 7) - 47 * (edge < 3)
    rgb = [196, 193, 185] + tone[..., None] - veins[..., None] * [46, 39, 31]
    _save('quartz', rgb)


def _walnut(rng):
    x, y, edge = _slab(512)
    # Long fibres cross gently curved growth rings; the outer band is mitred.
    cross = 510 - abs(y) < 430 - abs(x)
    end = cross & (edge < 28)
    u = np.where(end, y, x)
    v = np.where(end, x, y)
    board = np.floor((u + 530) / 106).astype(int)
    offset = rng.uniform(-400, 400, 10)[board]
    swirl = 7 * _noise(rng, x.shape, 6, 16) + 1.4 * _noise(rng, x.shape, 24, 60)
    radius = np.hypot(u % 106 - 38 + swirl, 48 + .085 * (v - offset))
    rings = np.cos(.75 * radius + .33 * swirl)
    fibres = _noise(rng, x.shape, 26, 420)
    tone = (rng.uniform(-11, 12, 10)[board] + 7 * fibres + 4 * _noise(rng, x.shape, 8, 65)
            - 2.2 * (rings + 1) ** 3 + 3 * rng.standard_normal(x.shape))
    tone -= 19 * ((u % 106 < 1.7) & (edge > 30))
    tone -= 40 * (edge < 29)
    tone += 26 * (edge < 5)
    rgb = [147, 99, 68] + tone[..., None] * [1, .91, .7]
    rgb[(abs(edge - 29) < 2) | (abs(edge - 36) < 1.3)] = [215, 171, 104]
    _save('walnut', rgb, 48)


def _cutting_mat(rng):
    # Draw in millimetres, then downsample. Reserve bolder index marks for
    # the perimeter, outside the robot's working rectangle.
    y, x = np.indices((1020, 860))
    x, y = abs(x - 430), abs(y - 510)
    dx, dy = 430 - x, 510 - y
    edge = np.minimum(dx, dy)
    across = np.where(dx < dy, y, x)
    rgb = [55, 106, 117] + _noise(rng, x.shape, 48, 48)[..., None] * 1.8
    grid = (x % 50 == 0) | (y % 50 == 0)
    rgb[grid & (edge >= 24)] = [102, 153, 156]
    cross = ((x % 100 == 0) & ((y + 4) % 100 <= 8)) | ((y % 100 == 0) & ((x + 4) % 100 <= 8))
    rgb[cross & (edge >= 24)] = [173, 199, 192]
    rgb[edge <= 24] = [32, 60, 72]
    ticks = (across % 10 == 0) & (edge >= 15)
    ticks |= (across % 50 <= 1) & (edge >= 9)
    rgb[((edge <= 23) & ticks) | (edge == 24)] = [190, 211, 194]
    rgb[(dx + dy < 84) & (edge > 4)] = [32, 60, 72]
    rgb[((dx + dy < 81) & (dx + dy > 75) & (edge >= 7)) |
        ((edge >= 7) & (edge <= 11) & (dx + dy < 81))] = [245, 177, 53]
    rgb[edge < 4] = [157, 164, 164]
    image = Image.fromarray(rgb.astype('uint8')).resize((516, 612), Image.Resampling.LANCZOS)
    _save('cutting_mat', np.array(image), 32)


def _panels():
    # Relief and edge highlights baked into a single small map per door type.
    y, x = np.indices((128, 256))
    d = np.minimum(np.minimum(x, 255 - x), np.minimum(y, 127 - y))
    relief = 220 + 16 * (y < 2) - 55 * (d == 0) - 10 * (y >= 125)
    relief -= 38 * ((d >= 16) & (d <= 18)) + 14 * (d >= 19)
    relief += 26 * ((d == 15) | (d == 19))
    relief = relief - (d > 19) * 39 * np.exp(-(d - 19.) / 6)
    shade = 68 * np.exp(-(abs((x-128)/49)**8 + ((y-53)/8)**2))
    _save('shaker', np.repeat((relief - shade)[..., None], 3, axis=2))
    flutes = 171 + 36 * np.sin(x * np.pi / 4) - 28 * (x % 8 < 2)
    _save('tambour', np.repeat(np.where(d >= 19, flutes, relief)[..., None], 3, axis=2))


def _tile(rng):
    y, x = np.indices((192, 384))
    u, v = (x + 48 * (y // 48 % 2)) % 384, y % 48
    tint = rng.uniform(-8, 7, (4, 4))[y // 48, u // 96]
    u %= 96
    bevel = 15 * ((u == 2) | (v == 2)) - 24 * ((u == 95) | (v == 47))
    tile = [225, 224, 214] + (tint + bevel + 2 * _noise(rng, x.shape, 24, 48))[..., None]
    tile[(u < 2) | (v < 2)] = [156, 163, 158]
    _save('metro', tile)


def _floors(rng):
    # The existing floor spans 4.8 m. Include the soft falloff below the toe
    # kicks in the finish: no transparent decals or additional shadow passes.
    y, x = np.indices((480, 480)) - 240  # centimetres
    shade = np.clip((-x-115)*.028, 0, .52) * np.clip((149-abs(y))*.06, 0, 1)
    shade += .36 * np.clip((84 - np.maximum(abs(x), abs(y))) * .03, 0, 1)
    a, b = abs((x+7) % 24 - 12), abs(y % 24 - 12)
    floor = np.full((480, 480, 3), [182, 177, 163])
    floor[(a == 0) | (b == 0) | (a + b <= 5)] = [134, 130, 120]
    floor[a + b <= 4] = [60, 79, 76]
    _save('octagon', floor * (1-shade[..., None]))

    # Chevron parquet, with alternating grain direction at each mitre.
    v = abs(y % 76 - 38)
    planks = rng.uniform(-10, 10, (16, 40))[y//38, (x+v)//14]
    planks -= 29 * ((v == 0) | (v == 38) | ((x+v) % 14 == 0))
    wood = [176, 151, 120] + planks[..., None]
    _save('parquet', wood * (1-shade[..., None]))

    concrete = [121, 134, 143] + 4 * _noise(rng, x.shape, 68, 68)[..., None]
    concrete[(x % 60 == 0) | (y % 60 == 0)] -= 19
    stripe = (abs(x+124) < 4) & (abs(y) < 134)
    concrete[stripe] = [63, 73, 80]
    concrete[stripe & ((x+y) % 16 < 8)] = [232, 167, 55]
    _save('concrete', concrete * (1-shade[..., None]))


def _brushed_metal():
    y, x = (np.indices((96, 96)) - 47.5) / 48
    r = np.hypot(x, y)
    tone = 176 + 40 * np.cos(2*np.arctan2(y, x) + .84) + 9 * np.sin(86 * r)
    tone -= 58 * (r > .94) + 36 * (abs(r - .78) < .027)
    _save('brushed', np.repeat(tone[..., None], 3, axis=2))


def _hardware():
    y, x = np.indices((32, 32)) - 16
    r = np.hypot(x, y)
    board = np.full((32, 32, 3), [142, 158, 170])
    board[r < 6] += np.where(y[r < 6, None] < 0, -28, 40)
    board[r < 4.2] = [49, 63, 76]
    _save('pegboard', board)

    # Pressed channels, label pockets and highlights in the enamel, rather
    # than extra geometry for every flange, fastener and paper insert.
    y, x = np.indices((64, 256))
    red = [223, 65, 49] - (y//3)[..., None]
    red[(y < 2) | (x < 2)] += 24
    red[(y > 60) | (x > 252)] -= 18
    red[(abs(x-128) < 112) & (abs(y-17) < 10)] = [43, 52, 67]
    red[(abs(x-128) < 112) & (y == 27)] = [246, 128, 101]
    red[(abs(x-203) < 23) & (abs(y-42) < 6)] = [133, 39, 31]
    red[(abs(x-203) < 20) & (abs(y-42) < 4)] = [211, 210, 199]
    _save('toolbox', red)
    y, x = np.indices((64, 96))
    blue = [61, 126, 185] - (y//3)[..., None]
    blue[y < 9] = [29, 67, 102]
    blue[(y == 9) | (x == 2) | (x == 93)] = [93, 161, 215]
    blue[(abs(x-48) < 29) & (abs(y-37) < 14)] = [28, 79, 121]
    blue[(abs(x-48) < 24) & (abs(y-37) < 9)] = [237, 230, 205]
    _save('parts_bin', blue)


if __name__ == '__main__':
    OUT.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(1229)
    _quartz(rng)
    _walnut(rng)
    _cutting_mat(rng)
    _panels()
    _tile(rng)
    _hardware()
    _floors(rng)
    _brushed_metal()
