"""Head-only synthetic RGB-D pairs, without a renderer, robot or HTTP server."""
import json

import numpy as np
import pytest

from sim.placement_check import verify


TARGET = (45, 73)
DROP = (161, 74)
ITEM = (161, 52, 181)
CUP = (74, 154, 145)


def frame():
    # Mirrored overhead camera. Non-zero table altitude and a raised box floor.
    params = dict(K=[[-400., 0., 114.5], [0., 400., 79.5], [0., 0., 1.]],
                  T_world_cam=[[1., 0., 0., .1], [0., -1., 0., -.2],
                               [0., 0., -1., .72], [0., 0., 0., 1.]])
    depth = np.full((160, 230), .6, dtype=np.float32)
    rgb = np.full((*depth.shape, 3), (188, 170, 135), dtype=np.uint8)
    depth[27:122, 114:210] = .594
    rgb[27:122, 114:210] = (153, 111, 76)
    return [(depth, params), (depth.copy(), params), (rgb, params)]


def paint(view, uv, color=ITEM, *, depth=.554, half=(13, 13)):
    u, v = uv
    w, h = half
    patch = np.s_[v-h:v+h, u-w:u+w]
    view[0][0][patch] = depth
    view[2][0][patch] = color


def pair(color=ITEM):
    before, after = frame(), frame()
    paint(before, TARGET, color, depth=.560)
    return before, after


def check(before, after, expected, target=TARGET, drop=DROP):
    report = verify(before, after, target, drop)
    json.dumps(report, allow_nan=False)
    assert report['confirmed'] is expected, report
    assert any('\u4e00' <= c <= '\u9fff' for c in report['reason'])
    return report


@pytest.mark.parametrize('color', [ITEM, (35, 150, 61), (135, 135, 135)])
def test_offset_placement_next_to_existing_cup(color):
    before, after = pair(color)
    for view in before, after:
        paint(view, (146, 74), CUP, depth=.510, half=(18, 22))
    # The click itself is covered by the old cup. The new item is partly
    # shadowed, touches the cup in the image and overlaps its former silhouette.
    paint(after, (174, 73), np.asarray(color) * .72)
    check(before, after, True)


def test_hollow_object_and_mirrored_coordinates():
    before, after = pair(CUP)
    paint(before, TARGET, CUP, depth=.595, half=(10, 10))
    paint(after, DROP, CUP)
    paint(after, DROP, CUP, depth=.589, half=(10, 10))
    for view in before, after:
        for index in (0, 2):
            image, params = view[index]
            view[index] = (image[::-1, ::-1], params)
    check(before, after, True, (184, 86), (68, 85))


@pytest.mark.parametrize('depth', [.560, .38, np.nan, 0.])
def test_unchanged_occluded_or_missing_source(depth):
    before, after = pair()
    paint(after, TARGET, depth=depth)
    paint(after, DROP)
    check(before, after, False)


def test_partial_removal_is_not_enough():
    before, after = pair()
    paint(after, TARGET, half=(10, 10), depth=.560)
    paint(after, DROP)
    check(before, after, False)


@pytest.mark.parametrize('shift', [0, 8, 31])
def test_preexisting_lookalike_is_not_a_delivery(shift):
    before, after = pair()
    paint(before, (144, 74))
    paint(after, (144 + shift, 74))
    check(before, after, False)


@pytest.mark.parametrize('color, depth, half', [
    (CUP, .554, (13, 13)),        # unrelated object
    (ITEM, .594, (13, 13)),       # shadow / colour change only
    (ITEM, .593, (13, 13)),       # depth jitter
    (ITEM, .554, (3, 5)),         # small patch
    (ITEM, .32, (13, 13)),        # elevated arm
    (ITEM, .554, (43, 32)),       # too large
    (ITEM, .554, (35, 4)),        # narrow finger
    (ITEM, np.nan, (13, 13)),     # missing depth
])
def test_negative_destination_evidence(color, depth, half):
    before, after = pair()
    paint(after, DROP, color, depth=depth, half=half)
    check(before, after, False)


def test_new_arm_over_old_cup_touches_item_sized_patch():
    before, after = pair()
    paint(before, (135, 74), CUP, depth=.53)
    paint(after, (135, 74), (40, 41, 46), depth=.38)
    paint(after, DROP)
    check(before, after, False)


def test_missing_before_depth_is_not_free_space():
    before, after = pair()
    paint(before, DROP, depth=np.nan)
    paint(after, DROP)
    check(before, after, False, drop=(145, 74))


def test_lookalike_far_from_drop():
    before, after = pair()
    paint(after, (75, 23), depth=.560)
    check(before, after, False)


def test_invalid_inputs_fail_closed():
    before, after = pair()
    paint(after, DROP)
    check(before, after, False, target=(-1, 1))
    check(before, after, False, drop=(230, 74))
    check(before, after, False, target=(90, 45))
    check(before, after, False, drop=TARGET)
    check(None, after, False)
    check(before[:2] + [before[0]], after, False)
    after[0][1]['T_world_cam'][0][3] += .01
    check(before, after, False)
