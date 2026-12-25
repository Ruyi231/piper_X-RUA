"""Synthetic depth/segment tests: no renderer, robot, or service."""
import json

import numpy as np
import pytest

from shared.schemas import RegionRequest
from sim import perception
from sim.region_profile import summarize


def _query(depth, z_range, include_points):
    # Camera looks down from 750 mm: world Z is not optical depth.
    pose = np.diag([1., -1., -1., 1.])
    pose[2, 3] = .75
    camera = dict(K=np.diag([-300., 300., 1.]), T_world_cam=pose)
    req = RegionRequest(frame_id='f1', cam_id='head_overview', roi=((1, 1), (3, 3)),
                        stride=2, z_range_mm=z_range)
    return perception.region(depth, camera, req, include_points=include_points)


@pytest.mark.parametrize('include_points', [False, True])
def test_empty_z_selection_reports_sampled_world_range_and_allows_same_frame(include_points):
    depth = np.full((5, 5), .1)
    depth[1::2, 1::2] = [[.5, np.nan], [0., .625]]
    empty = _query(depth, (0, 100), include_points)
    assert empty['code'] == 'EMPTY_SELECTION' and empty['frame_id'] == 'f1'
    assert empty['count'] == empty['valid_count'] == 0 and not empty['downsampled']
    assert empty['raw_valid_count'] == 2 and empty['raw_z_range_mm'] == [125., 250.]
    assert '同一帧' in empty['message'] and 'z_range_mm' in empty['message']
    json.dumps(empty, allow_nan=False)
    one = _query(depth, (125, 125), include_points)
    assert 'code' not in one and one['count'] == one['valid_count'] == 1
    assert one['span_mm'] == [0., 0., 0.] and one['median_mm'][2] == 125.
    if include_points:
        assert one['uv'] == [[3, 3]] and one['xyz_mm'][0][2] == 125.
    else:
        assert 'uv' not in one and 'xyz_mm' not in one


@pytest.mark.parametrize('valid_pixel,code', [(None, 'SENSOR_ERROR'), ((0, 0), 'INSUFFICIENT_POINTS'),
                                               ((2, 2), 'INSUFFICIENT_POINTS')])
@pytest.mark.parametrize('z_range', [None, (0, 100)])
def test_no_depth_on_sample_lattice(valid_pixel, code, z_range):
    depth = np.full((5, 5), np.nan)
    depth[1::2, 1::2] = [[0., np.inf], [-1., np.nan]]
    if valid_pixel:
        depth[valid_pixel] = .5
    result = _query(depth, z_range, True)
    assert result['code'] == code and result['valid_count'] == result['count'] == 0
    assert 'raw_z_range_mm' not in result
    json.dumps(result, allow_nan=False)


def _profile(points, support=0., rim=0.):
    segment = perception.Segment(np.asarray(points), np.ones((1, len(points)), bool),
                                 np.float32(support), np.float32(rim), np.array([[999., 999., 999.]]))
    result = summarize(segment, np.array([7, -2, 36], dtype=np.float32))
    json.dumps(result, allow_nan=False)
    return result


def test_visible_stats_and_support_relative_bands():
    points = np.array([[1, 2, 16], [7, -2, 36], [5, 6, 22], [3, 4, 17],
                       [0, 0, np.nan], [np.inf, 0, 80]], dtype=np.float32)
    profile = _profile(points, support=12, rim=27)
    assert profile['anchor_mm'] == [7, -2, 36]
    assert (profile['support_mm'], profile['rim_mm'], profile['height_mm']) == (12, 27, 24)
    assert profile['count'] == len(profile['points_mm']) == 4
    assert profile['min_mm'] == [1, -2, 16] and profile['max_mm'] == [7, 6, 36]
    assert profile['span_mm'] == [6, 8, 20] and profile['median_mm'] == [4, 3, 19.5]
    first, last = profile['bands']
    assert first == dict(z_range_mm=[12, 22], count=3, min_mm=[1, 2, 16], max_mm=[5, 6, 22],
                         span_mm=[4, 4, 6], median_mm=[3, 4, 17])
    assert last['z_range_mm'] == [32, 42] and last['count'] == 1
    assert profile['low_evidence'] is True


def _plane():
    x, y = np.mgrid[-20:21, -20:21]
    return np.column_stack((x.ravel(), y.ravel(), np.full(x.size, 40.)))


@pytest.mark.parametrize('with_wall', [False, True])
def test_broad_top_suffices_even_with_only_one_visible_wall(with_wall):
    points = _plane()
    if with_wall:
        wall = points[:, [2, 0, 1]]+[-20, 0, 24]
        points = np.vstack((points, wall[wall[:, 2] < 40]))
    profile = _profile(points)
    assert profile['height_mm'] == 40 and profile['low_evidence'] is False
    assert profile['quality']['reasons'] == []
    assert sum(b['count'] for b in profile['bands']) == len(points)


def test_rotated_thin_sections_despite_broad_bounds_and_dense_returns():
    along, z = np.mgrid[-25:26, 4:45]
    points = np.column_stack((along.ravel(), -along.ravel(), z.ravel()))
    profile = _profile(points)
    assert min(profile['span_mm']) >= 40 and profile['low_evidence'] is True
    assert profile['quality']['reasons'] == ['weak_cross_section']


def test_repeated_and_missing_returns_are_not_added_evidence():
    sparse = _plane()[::50]
    profile = _profile(np.repeat(sparse, 50, axis=0))
    assert profile['low_evidence'] is True
    assert profile['quality']['occupied_voxels'] <= len(sparse)
    assert 'sparse_voxels' in profile['quality']['reasons']
    empty = _profile([[np.nan, 0., 0.]])
    assert empty['count'] == 0 and empty['low_evidence'] is True
    assert empty['height_mm'] is None and empty['points_mm'] == empty['bands'] == []


def test_spatial_samples_keep_actual_extrema_and_ignore_input_order():
    points = np.vstack((_plane(), np.repeat([[0., 0., 40.]], 5000, axis=0),
                        [[-21, 2, 40], [21, 2, 40], [1, -21, 39], [2, 21, 41], [0, 0, 4], [0, 0, 42]]))
    profile = _profile(points)
    assert _profile(points[::-1]) == profile
    assert profile['count'] == sum(b['count'] for b in profile['bands']) == len(points)
    assert profile['median_mm'] == np.median(points, axis=0).tolist()
    samples = np.array(profile['points_mm'])
    assert 0 < len(samples) <= 512
    assert set(map(tuple, samples)) <= set(map(tuple, points))
    np.testing.assert_array_equal(samples.min(axis=0), points.min(axis=0))
    np.testing.assert_array_equal(samples.max(axis=0), points.max(axis=0))
    # Uneven pixel density must not starve any quadrant of the surface.
    for x in (-1, 1):
        for y in (-1, 1):
            assert np.count_nonzero((samples[:, 0]*x > 0) & (samples[:, 1]*y > 0)) > 20


@pytest.mark.parametrize('bad_value', [np.nan, np.inf])
def test_nonfinite_reference_is_not_replaced_with_an_assumed_position(bad_value):
    segment = perception.Segment(_plane(), np.ones((41, 41), bool), 0., 0., np.empty((0, 3)))
    with pytest.raises(perception.VisionError) as err:
        summarize(segment, np.array([0., 0., bad_value]))
    assert err.value.code == 'INSUFFICIENT_POINTS'


def test_different_height_strips_do_not_form_a_single_wide_section():
    x, z = np.mgrid[-20:21, 4:41]
    y = 12*np.ceil(z/10)
    profile = _profile(np.column_stack((x.ravel(), y.ravel(), z.ravel())))
    assert min(profile['span_mm']) >= 36
    assert profile['low_evidence'] is True
    assert profile['quality']['reasons'] == ['weak_cross_section']
