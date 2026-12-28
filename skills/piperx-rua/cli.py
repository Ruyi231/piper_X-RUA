"""Piper X RUA client: one loopback request, one UTF-8 JSON result, no retries."""
import argparse
from http.client import HTTPConnection, HTTPException
import json
import os
import sys


class Parser(argparse.ArgumentParser):
    def error(self, message):
        raise ValueError(message)


def request(argv=None):
    parser = Parser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    diagnostics = commands.add_parser('diagnostics', help='read a saved --brief result locally; no HTTP')
    diagnostics.add_argument('uid')
    diagnostics.add_argument('--section', choices=('steps', 'inspection', 'geometry', 'grasp', 'verification',
                                                 'evaluations', 'obstruction', 'collision', 'preview', 'issues', 'all'),
                             default='all')
    commands.add_parser('state')
    commands.add_parser('scenes')
    commands.add_parser('look', help='idle check + head grid and side image, one request')
    commands.add_parser('estop')
    commands.add_parser('reset').add_argument('--scene')
    commands.add_parser('observe').add_argument('--grid', action='store_true')
    pixel = commands.add_parser('pixel2world')
    pixel.add_argument('--cam', dest='cam_id', required=True)
    pixel.add_argument('--frame-id')
    pixel.add_argument('--patch-radius', type=int, default=2)
    for axis in 'uv':
        pixel.add_argument('--'+axis, type=int, required=True)
    for command in ('check', 'move-traj', 'move-arc', 'gripper'):
        sub = commands.add_parser(command)
        sub.add_argument('--arm', choices=['left', 'right'], required=True)
        if command in ('check', 'move-traj'):
            sub.add_argument('--waypoints', required=True, help='JSON array or - for stdin')
        if command.startswith('move-'):
            sub.add_argument('--duration', dest='duration_s', type=float)
        if command == 'move-traj':
            sub.add_argument('--max-speed', dest='max_speed_mps', type=float, default=.25)
        if command == 'move-arc':
            for axis in 'xyz':
                sub.add_argument('--'+axis, type=float, required=True)
            sub.add_argument('--clearance', dest='clearance_mm', type=float, default=80)
            sub.add_argument('--rpy', dest='target_rpy_deg', type=float, nargs=3)
        if command == 'gripper':
            sub.add_argument('--action', choices=['open', 'close', 'set'], required=True)
            sub.add_argument('--opening', dest='opening_mm', type=float)
    analyze = commands.add_parser('analyze-region', help='measure local geometry; optional wrist motion')
    analyze.add_argument('--frame-id', required=True)
    analyze.add_argument('--suggest-grasps', action='store_true', default=None,
                         help='include optional geometric poses; never choose a pose or move for suggestions')
    analyze.add_argument('--target', dest='target_uv', type=int, nargs=2, required=True, metavar=('U', 'V'))
    analyze.add_argument('--scan', choices=['off', 'auto', 'always'], default='off',
                         help='off: fixed views only (default); auto/always authorize wrist motion')
    analyze.add_argument('--arm', choices=['left', 'right', 'auto'],
                         help='required for scans; auto only when both arms are authorized')
    for name in ('cloud', 'measure'):
        region = commands.add_parser(name)
        region.add_argument('--frame-id', required=True)
        region.add_argument('--cam', dest='cam_id', default='head_overview')
        region.add_argument('--roi', nargs=4, type=int, required=True, metavar=('U0', 'V0', 'U1', 'V1'))
        region.add_argument('--z-range', dest='z_range_mm', nargs=2, type=float)
        region.add_argument('--stride', type=int, default=4)
    for name in ('evaluate-grasps', 'inspect-grasps'):
        batch = commands.add_parser(name)
        batch.add_argument('--arm', choices=['left', 'right'], required=True)
        batch.add_argument('--frame-id', required=True)
        batch.add_argument('--candidates', required=True, help='JSON array or - for stdin')
        if name == 'inspect-grasps':
            batch.add_argument('--target', dest='target_uv', type=int, nargs=2, required=True)
    evaluate = commands.add_parser('evaluate-grasp')
    evaluate.add_argument('--arm', choices=['left', 'right'], help='exclude only the moving arm from depth checks')
    evaluate.add_argument('--frame-id', required=True)
    evaluate.add_argument('--xyz', dest='xyz_mm', type=float, nargs=3, required=True)
    evaluate.add_argument('--rpy', dest='rpy_deg', type=float, nargs=3, required=True)
    evaluate.add_argument('--opening', dest='opening_mm', type=float, required=True)
    evaluate.add_argument('--width', dest='expected_width_mm', type=float, help='optional clearance estimate (mm)')
    for name in ('preview', 'execute-program'):
        program = commands.add_parser(name, aliases=['check-program'] if name == 'preview' else [])
        program.add_argument('--arm', choices=['left', 'right'], help='default when not specified per action')
        program.add_argument('--frame-id', required=True)
        program.add_argument('--finish', choices=['home', 'standby', 'retreat', 'hold'])
        program.add_argument('--actions', required=True, help='JSON array or - to read JSON from stdin')
    compare = commands.add_parser('compare-programs', help='offline geometry checks; check each evaluation')
    compare.add_argument('--preflight', choices=['geometry', 'physics'], help='physics is a simulation-only diagnostic')
    recover = commands.add_parser('recover-comparison', help='read a bound geometry receipt locally; no HTTP')
    for batch in (compare, recover):
        batch.add_argument('--receipt-id', required=batch is recover, help='fresh 32-hex id for --brief geometry')
        batch.add_argument('--frame-id', required=True)
        batch.add_argument('--repair-retreat', action='store_true', default=None,
                           help='offline only: propose a tested detour for a blocked post-handover exit')
        batch.add_argument('--programs', required=True, help='1-4 programs as JSON array or - for stdin')
    sequence = commands.add_parser('sequence')
    sequence.add_argument('--arm', choices=['left', 'right'], required=True)
    sequence.add_argument('--actions', required=True, help='JSON array or - for stdin')
    for name in ('plan-grasp', 'pick-place', 'tidy-item'):
        skill = commands.add_parser(name)
        if name == 'tidy-item':
            skill.add_argument('--scan', choices=['off', 'auto', 'always'],
                               help='authorize wrist observation motion before grasping (default off)')
            skill.add_argument('--arm', choices=['auto', 'left', 'right'], default='auto')
        else:
            skill.add_argument('--arm', choices=['left', 'right'], required=True)
        skill.add_argument('--frame-id', required=name != 'pick-place')
        source = skill.add_mutually_exclusive_group(required=True)
        source.add_argument('--target', dest='target_uv', type=int, nargs=2)
        skill.add_argument('--part', dest='grasp_part', choices=['auto', 'body', 'handle'], default='auto')
        skill.add_argument('--strategy', choices=['auto', 'top', 'tilted', 'side'], default='auto')
        if name == 'pick-place':
            source.add_argument('--object', dest='target', choices=['blue_mug', 'orange_cube'])
        if name in ('pick-place', 'tidy-item'):
            skill.add_argument('--destination', dest='destination_uv', type=int, nargs=2,
                               required=name == 'tidy-item')
            skill.add_argument('--clearance', dest='clearance_mm', type=float, default=80)
            end = skill.add_mutually_exclusive_group()
            end.add_argument('--no-home', dest='return_home', action='store_false', default=None)
            end.add_argument('--finish', choices=['home', 'standby', 'retreat', 'hold'])
            skill.add_argument('--allow-reorient', dest='keep_upright', action='store_false')
    for name in ('tidy-item', 'execute-program', 'preview', 'compare-programs', 'analyze-region',
                 'evaluate-grasp', 'evaluate-grasps', 'inspect-grasps'):
        commands.choices[name].add_argument('--brief', action='store_true', help='small receipt + local diagnostics id')
    args = {k: v for k, v in vars(parser.parse_args(argv)).items() if v is not None}
    cmd = args.pop('command')
    if cmd == 'check-program':
        cmd = 'preview'
    brief = args.pop('brief', False)
    uid = args.pop('receipt_id', None)
    recover = cmd == 'recover-comparison'
    if recover:
        cmd = 'compare-programs'
    if uid is not None:
        if not (brief or recover) or args.pop('preflight', 'geometry') != 'geometry':
            raise ValueError('--receipt-id is only for --brief geometry comparisons')
    if brief or recover or cmd in ('diagnostics', 'analyze-region'):
        import receipts
    if cmd == 'diagnostics':
        return receipts.read(**args)
    if cmd == 'analyze-region' and args['scan'] != 'off' and 'arm' not in args:
        invalid = dict(ok=False, code='INVALID_REQUEST', message='--scan auto/always requires --arm',
                       failure_phase='local_validation', sent=False, executed=False, steps=[])
        return receipts.receipt(cmd, invalid) if brief else receipts.archive(invalid)
    if cmd in ('cloud', 'measure'):
        roi = args['roi']
        args['roi'] = [roi[:2], roi[2:]]
    if cmd in ('preview', 'compare-programs', 'execute-program', 'sequence', 'check', 'move-traj',
               'evaluate-grasp', 'evaluate-grasps', 'inspect-grasps'):
        # Keep schema imports off the emergency stop and observation paths.
        from pathlib import Path
        root = str(Path(__file__).resolve().parents[2])
        if root not in sys.path:
            sys.path.insert(0, root)
        from shared.rua_input import prepare
        invalid = prepare(cmd, args)
        if invalid:
            if recover:
                return invalid
            import receipts
            return receipts.receipt(cmd, invalid) if brief else receipts.archive(invalid)
    if recover:
        return receipts.recover_comparison(uid, args)
    if cmd == 'pick-place':
        if 'target' in args:
            if 'destination_uv' in args or 'frame_id' in args:
                raise ValueError('--object uses a fresh image and storage box, not pixel arguments')
            args['destination'] = 'storage_box'
        elif 'frame_id' not in args or 'destination_uv' not in args:
            raise ValueError('--target requires --frame-id and --destination')
    if cmd == 'move-arc':
        args['target_xyz_mm'] = [args.pop(a) for a in 'xyz']
    if cmd == 'estop':
        args['active'] = True
    route = {'plan-grasp': 'plan_grasp', 'pick-place': 'pick_and_place', 'tidy-item': 'tidy_item',
             'analyze-region': 'analyze_region',
             'sequence': 'execute_sequence', 'cloud': 'get_pointcloud', 'measure': 'measure_geometry',
             'preview': 'preview_trajectory', 'compare-programs': 'compare_programs', 'execute-program': 'execute_program',
             'evaluate-grasp': 'evaluate_grasp', 'evaluate-grasps': 'evaluate_grasps', 'inspect-grasps': 'inspect_grasps',
             'move-arc': 'move_arc', 'move-traj': 'move_trajectory', 'check': 'check_reachability',
             'pixel2world': 'pixel_to_3d'}.get(cmd, cmd)
    if cmd == 'observe':
        route += '?overlay_grid=' + str(args.pop('grid')).lower()
    method = 'GET' if cmd in ('observe', 'state', 'look', 'scenes') else 'POST'
    body = json.dumps(args, allow_nan=False) if method == 'POST' else None

    def dispatch():
        try:
            # A cold GL context may need >4s for the first frame. One request only.
            response = send(method, route, body, timeout=8 if cmd == 'look' else 150)
            if cmd == 'compare-programs':
                from handover import annotate
                annotate(args['programs'], response)
            return response
        except (ValueError, OSError, HTTPException) as exc:
            if not brief and cmd not in ('analyze-region', 'measure', 'cloud'):
                raise
            return dict(ok=False, code='UNKNOWN', message=f'{exc}; do not retry')

    if uid is not None:
        # The caller retains the id even if stdout is lost in its entirety.
        with receipts.reserve(uid) as file:
            result = dispatch()
            json.dump(dict(result, _comparison_request=args), file, ensure_ascii=False, allow_nan=False)
        return dict(receipts.summarize(cmd, result), diagnostics_id=uid)
    result = dispatch()
    if brief:
        return receipts.receipt(cmd, result)
    if cmd == 'analyze-region':
        return receipts.archive(result, dict(result, executed=receipts.analysis_executed(result)))
    if cmd in ('measure', 'cloud') and not result.get('ok'):
        import receipts
        return receipts.archive(result)
    if cmd in ('evaluate-grasp', 'evaluate-grasps', 'preview', 'compare-programs', 'inspect-grasps'):
        import receipts
        if cmd != 'inspect-grasps' and result.get('steps') == []:
            result.setdefault('executed', False)
        return receipts.archive(result)
    return result


def send(method, route, body=None, *, timeout):
    conn = HTTPConnection('127.0.0.1', int(os.environ.get('PIPERX_PORT', '8000')), timeout=timeout)
    try:
        conn.request(method, '/api/'+route, body, {'Content-Type': 'application/json'})
        response = conn.getresponse()
        result = json.loads(response.read())
        if response.status == 200 and not isinstance(result, dict):
            raise ValueError('Invalid server response')
        if response.status != 200:
            failure = dict(ok=False, status=response.status, error=result)
            if isinstance(result, dict):
                for key in ('code', 'message', 'failed_index', 'steps'):
                    if key in result:
                        failure[key] = result[key]
                if route in ('measure_geometry', 'get_pointcloud') and 'raw_z_range_mm' in result:
                    failure['raw_z_range_mm'] = result['raw_z_range_mm']
            return failure
        # Legacy Web clients receive task metadata. Never give a vision agent
        # simulator-only object poses, completion flags or collision contacts.
        for payload in (result, result.get('state')):
            if isinstance(payload, dict):
                for key in ('objects', 'object_mm', 'task_success', 'task_progress', 'in_box'):
                    payload.pop(key, None)
        return result
    finally:
        conn.close()


def run(argv=None):
    """Return the same result to the command line and in-process callers."""
    try:
        return request(argv)
    except (ValueError, OSError, HTTPException) as error:
        return dict(ok=False, error=str(error))


if __name__ == '__main__':
    sys.stdout.reconfigure(encoding='utf-8')
    data = run()
    # A redirected Windows pipe may be read as GBK even when we write UTF-8.
    # JSON escapes round-trip Unicode in both encodings; keep terminals readable.
    print(json.dumps(data, ensure_ascii=not sys.stdout.isatty(), allow_nan=False, separators=(',', ':')))
    sys.exit(0 if data.get('ok', True) and data.get('valid', True) else 1)
