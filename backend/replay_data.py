"""Visualization data derived from public commands, FK and already captured RGB-D.

All projection, compression and serialization runs on the recording worker.
No scene, object state, extra exposures or action API is available here.
"""
import json
import math

import numpy as np
from PIL import Image

from shared.schemas import CAMERAS
from .recording_store import save_json


def _clean(value):
    if isinstance(value, np.generic):
        value = value.item()
    if isinstance(value, dict):
        return {k: _clean(v) for k, v in value.items() if v is not None and k != 'frame_id'
                and not k.endswith('_path')}
    if isinstance(value, (tuple, list)):
        return [_clean(item) for item in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def begin(take, start, action, params, origins):
    request = _clean(params)
    row = dict(t_ms=take.ms(start), number=len(take.events), action=action, code='IN_PROGRESS',
               ok=None, executed=None, arm=params.get('arm'), request=request)
    token = params.get('frame_id')
    if take.exposure and token == take.exposure[0]:
        row['observation'] = take.exposure[1]
    if token and action == 'compare_programs':
        take.comparison = token, row
    if token and action == 'execute_program' and take.comparison and take.comparison[0] == token:
        # Only identify a unique verbatim submission, never infer the agent's
        # choice from a passing score, a similar endpoint or a previous frame.
        compared = take.comparison[1]
        matches = [i for i, plan in enumerate(compared['request']['programs']) if plan == request]
        if len(matches) == 1:
            row.update(compared_event=compared['number'], submitted_candidate=matches[0])
            compared.setdefault('submissions', []).append(dict(event=row['number'], candidate=matches[0]))
    if programs := request.get('programs'):
        for i, program in enumerate(programs):
            _waypoints(row, program, origins, i)
    else:
        _waypoints(row, request, origins, 0)
    take.events[start] = row


def _path(row, candidate, arm, kind, xyz):
    candidate = row.get('submitted_candidate', candidate)
    prefix = f'方案 #{candidate} · ' if row['action'] == 'compare_programs' else ''
    label = prefix + ('左臂' if arm == 'left' else '右臂')
    row.setdefault('paths', []).append(dict(label=label, candidate=candidate, arm=arm,
                                          kind=kind, ok=None, xyz_mm=xyz))


def _waypoints(row, request, origins, index):
    # Do not invent waypoints for clearance, IK or return_home. The optional
    # second layer contains the *compiled* path, including the finish policy.
    paths = {}
    for action in request.get('actions', [request]):
        arm = action.get('arm') or request.get('arm')
        if arm not in origins:
            continue
        points = [w['xyz_mm'] for w in action.get('waypoints', [])]
        if xyz := action.get('target_xyz_mm'):
            points.append(xyz)
        if points:
            paths.setdefault(arm, [origins[arm]]).extend(points)
    for arm, points in paths.items():
        _path(row, index, arm, 'request', points)


def _partition(take, row, t, sample, source, color):
    info, xyz = sample
    check = dict(info, t_ms=t)
    if color == 'pickup' and 'submitted_candidate' in row:
        check['candidates'] = [row['submitted_candidate']]
    if len(xyz):
        colors = np.empty((len(xyz), 3), np.uint8)
        n = info['shown_matched']
        colors[:n], colors[n:] = (0, 133, 118), (199, 92, 26)
        view = None
        if color == 'pickup':
            # Two grasps can share the clock, sample count and TCP position
            # but have different attitudes. Bind each mask to its first plan.
            view = dict(candidate=check['candidates'][0], arm=check['arm'], stage=check['stage'],
                        shown_matched=n, tcp_mm=check['tcp_mm'])
        check['cloud'] = _save_cloud(take, row, t, source, xyz*1000, colors, color=color, pickup_view=view)
    return check


def add_previews(take, start, trace, captured_ms):
    row = take.events.get(start)
    if row is None:
        return
    if trace.incomplete:
        take.dropped += 1
    if captured_ms is not None:
        # Use the source exposure time, not plan completion or a release refresh.
        if trace.load_check is not None:
            row['load_check'] = _partition(take, row, captured_ms, trace.load_check,
                                           '负载复核 · 当前观测', 'registration')
        for sample in trace.pickup_masks():
            check = _partition(take, row, captured_ms, sample, '初抓归属 · 观测表面', 'pickup')
            row.setdefault('pickup_checks', []).append(check)
    for index, routes in trace.materialize().items():
        for arm, points in routes.items():
            _path(row, index, arm, 'preview', points)


def _executed(action, result):
    if result.get('steps'):
        return True
    if action in ('step', 'gripper', 'move_arc', 'move_trajectory'):
        if result['ok']:
            return True
        return False if result['code'] in ('BUSY', 'UNSUPPORTED', 'INVALID_REQUEST') else None
    if action in ('execute_program', 'execute_sequence', 'analyze_region', 'inspect_grasps',
                  'pick_and_place', 'tidy_item'):
        if result['code'] in ('ESTOP_ACTIVE', 'SENSOR_ERROR') or 'steps' not in result:
            return None  # an interrupted driver may not have acknowledged a step
    return False


def complete(take, start, end, action, result):
    row = take.events.get(start)
    if row is None:
        return
    row.update(end_ms=end, executed=_executed(action, result))
    # A successful wrist inspection rotates the token while retaining the
    # exact registered head/side photo. Keep the link, never export the token.
    token = (result.get('inspection') or {}).get('frame_id')
    if token and result['ok'] and take.exposure and row.get('observation') == take.exposure[1]:
        take.exposure = token, *take.exposure[1:]
    for key in ('ok', 'code', 'message', 'failed_stage', 'failed_index', 'failed_arm', 'failed_waypoint_idx',
                'failure_phase', 'blocking_action', 'busy_reason', 'planning_ms', 'steps',
                'collision', 'arm_finish', 'preflight', 'grip_state', 'limit_joints', 'grasp',
                'obstruction', 'pos_err_mm', 'rot_err_deg', 'inspection', 'evaluations',
                'min_mm', 'max_mm', 'median_mm', 'span_mm', 'valid_count', 'depth_m', 'valid'):
        if result.get(key) is not None:
            row[key] = _clean(result[key])
    if action == 'pixel_to_3d' and result.get('valid'):
        row['xyz_mm'] = result['xyz_mm']
    if result.get('selected_arm'):
        row['arm'] = result['selected_arm']
    evaluations = row.get('evaluations', [])
    if action == 'compare_programs':
        for evaluation in evaluations:
            if 'duplicate_of' in evaluation:
                for check in row.get('pickup_checks', []):
                    if evaluation['duplicate_of'] in check['candidates']:
                        check['candidates'].append(evaluation['index'])
                        check['candidates'].sort()
                for path in list(row.get('paths', [])):
                    if path['kind'] == 'preview' and path['candidate'] == evaluation['duplicate_of']:
                        _path(row, evaluation['index'], path['arm'], 'preview', path['xyz_mm'])
        row['passed_indices'] = [r['index'] for r in evaluations if r['ok']]
        first = next((r for r in evaluations if r.get('collision')), None)
        if first:
            row['collision'] = first['collision']
    for path in row.get('paths', []):
        i = path['candidate']
        verdict = evaluations[i] if i < len(evaluations) else result
        path.update(ok=verdict['ok'], code=verdict['code'])
    geometry = result.get('geometry')
    if geometry:
        row['geometry'] = _clean({k: v for k, v in geometry.items() if k != 'points_mm'})
        if geometry.get('points_mm'):
            _save_cloud(take, row, end, '选区 · 融合表面', np.asarray(geometry['points_mm']))
    if action == 'get_pointcloud' and result.get('xyz_mm'):
        points = np.asarray(result['xyz_mm'])
        rgb = None
        if take.exposure and row.get('observation') == take.exposure[1]:
            image = take.exposure[2].get(result['cam_id'])
            if image is not None:
                u, v = np.asarray(result['uv']).T
                rgb = image[0][v, u]
        _save_cloud(take, row, end, '选区 · '+result['cam_id'], points, rgb)


def exposure(take, start, frame):
    row = take.events.get(start)
    if row is None:
        return
    images, metadata = frame
    take.exposure = metadata['frame_id'], row['number'], images
    row.update(snapshots=[], calibration={})
    for cam in CAMERAS:
        if cam not in images:
            continue
        rgb, params = images[cam]
        name = take.folder / f"snap-{row['number']}-{cam}.png"
        Image.fromarray(rgb).save(name, compress_level=1)
        take.bytes += name.stat().st_size
        row['snapshots'].append(cam)
        row['calibration'][cam] = {k: params[k] for k in ('K', 'T_world_cam', 'mirrored') if k in params}


def _depth_points(view, rgb=None, region=None):
    from sim.perception import masked_cloud
    depth, params = view
    step = 5
    x, y, u, v = 0, 0, depth.shape[1]-1, depth.shape[0]-1
    if region is not None:
        (x, y), (u, v) = region.roi
        step = max(region.stride, math.ceil(math.sqrt((v-y+1)*(u-x+1)/12000)))
    patch = np.s_[y:v+1:step, x:u+1:step]
    k = np.array(params['K'], dtype=float)
    k[:2, 2] -= [x, y]
    k[:2] /= step
    camera = dict(K=k, T_world_cam=params['T_world_cam'])
    if region is None:
        mask = params.get('robot_depth_m', params.get('arm_depth_m'))
        if mask is not None:
            camera['arm_depth_m'] = mask[patch]
    with np.errstate(invalid='ignore'):
        cloud, _ = masked_cloud(depth[patch], camera)
    keep = np.isfinite(cloud).all(axis=-1) & (depth[patch] > 0)
    z = cloud[:, :, 2]
    if region is None:
        # Crop the room, not the data used by the planner. Thin the work
        # surface so that the silhouette remains visible when rotating.
        keep &= (np.abs(cloud[:, :, :2]) < [490, 570]).all(axis=2) & (z >= -2) & (z < 550)
        flat = z < 1
        flat[::3, ::3] = False
        keep &= ~flat
    elif region.z_range_mm:
        keep &= (z >= region.z_range_mm[0]) & (z <= region.z_range_mm[1])
    points = cloud[keep]
    return points, (rgb[patch][keep] if rgb is not None else _palette(points))


def _palette(points):
    # Unregistered depth is coloured by elevation, never with stale RGB.
    z = np.clip(points[:, 2:3]/220., 0., 1.)
    return np.rint([65, 133, 170]+z*[146, 63, -68]).astype(np.uint8)


def _save_cloud(take, event, t, source, points, rgb=None, *, color=None, inspection_view=None, pickup_view=None):
    if not len(points):
        return
    if len(points) > 12000:
        ids = np.linspace(0, len(points)-1, 12000, dtype=int)
        points = points[ids]
        if rgb is not None:
            rgb = rgb[ids]
    if color is None:
        color = 'rgb' if rgb is not None else 'height'
    if rgb is None:
        rgb = _palette(points)
    data = np.column_stack((np.round(points, 2), rgb)).tolist()
    index = len(take.clouds)
    meta = dict(index=index, event=event['number'], t_ms=t, count=len(data), source=source, color=color)
    if inspection_view is not None:
        meta['inspection_view'] = inspection_view
    if pickup_view is not None:
        meta['pickup_view'] = pickup_view
    take.bytes += save_json(take.folder / f'cloud-{index}.json', dict(**meta, points=data))
    take.clouds.append(meta)
    return index


def depth(take, start, t, source, views, region=None, inspection=None):
    row = take.events.get(start)
    if row is None or not views:
        return
    rgb = views[4][0] if len(views) >= 5 else views[2][0] if len(views) == 3 else None
    if region is not None and take.exposure and row.get('observation') == take.exposure[1]:
        view = take.exposure[2].get(region.cam_id)
        if view is not None:
            rgb = view[0]
    samples = [_depth_points(view, rgb if i == 0 else None, region) for i, view in enumerate(views[:2])]
    wrist = views[0][1].get('wrist_points_mm')
    if wrist is not None and len(wrist):
        samples.append((wrist, _palette(wrist)))
        source += ' + 腕部'
    # The stationary holding wrist is a concurrent depth source, not
    # another scan. Never paint it from the fixed camera's RGB or give
    # it an inspection ordinal. This is a visual sample, not a load mask.
    holder = views[0][1].get('holder_view')
    if holder is not None and region is None:
        arm, view = holder
        if arm in ('left', 'right') and view[1].get('robot_depth_m') is not None:
            measured = _depth_points(view)
            if len(measured[0]):
                samples.append(measured)
                source += ' + 持物腕 · '+arm+'_wrist'
    points, colors = map(np.vstack, zip(*samples))
    color = 'height' if rgb is None else 'rgb' if len(samples) == 1 else 'mixed'
    view = None
    if inspection is not None and len(views) == 1:
        # Associate by acquisition order, not the number of clouds saved:
        # an empty or dropped exposure must never shift W2 into W1's slot.
        ordinal, camera = inspection
        (image, params), = views
        height, width = image.shape
        view = dict(ordinal=ordinal, camera=camera, width=width, height=height,
                    K=np.asarray(params['K']).tolist(), T_world_cam=np.asarray(params['T_world_cam']).tolist())
    _save_cloud(take, row, t, source, points, colors, color=color, inspection_view=view)


def ply(path):
    """Downloadable world-mm XYZRGB, without a second persistent copy."""
    data = json.loads(path.read_bytes())['points']
    header = ('ply\nformat ascii 1.0\ncomment units mm\nelement vertex '+str(len(data))+'\n'
              'property float x\nproperty float y\nproperty float z\n'
              'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n')
    return header + ''.join(f'{x} {y} {z} {int(r)} {int(g)} {int(b)}\n' for x, y, z, r, g, b in data)
