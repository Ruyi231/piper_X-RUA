"""Piper X RUA client: one loopback request, one UTF-8 JSON result, no retries."""
import argparse
from http.client import HTTPConnection, HTTPException
import json
import os
import sys


SENSOR_ROUTES = {'look', 'observe', 'measure_geometry', 'get_pointcloud', 'pixel_to_3d'}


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
    analyze.add_argument('--view-yaw', dest='view_yaw_deg', type=float, metavar='DEG',
                         help='central wrist viewing direction, +X toward +Y; requires scan and left or right')
    analyze.add_argument('--view-yaws', dest='view_yaws_deg', type=float, nargs=2, metavar=('W1', 'W2'),
                         help='ordered wrist bearings, 30-120 degrees apart; instead of --view-yaw')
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
        program.add_argument('--hold-reason', choices=['user_requested', 'continuation'],
                             help='required to hold after a completed task instead of returning home')
        program.add_argument('--actions', required=True, help='JSON array or - to read JSON from stdin')
    compare = commands.add_parser('compare-programs', help='offline geometry checks; check each evaluation')
    compare.add_argument('--preflight', choices=['geometry'], help='validate only sensed geometry')
    recover = commands.add_parser('recover-comparison', help='read a bound geometry receipt locally; no HTTP')
    for batch in (compare, recover):
        batch.add_argument('--receipt-id', required=batch is recover, help='fresh 32-hex id for --brief geometry')
        batch.add_argument('--frame-id', required=True)
        batch.add_argument('--programs', required=True, help='1-4 programs as JSON array or - for stdin')
    for name in ('execute-program', 'preview', 'compare-programs', 'analyze-region',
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
    validate = cmd in ('preview', 'compare-programs', 'execute-program', 'check', 'move-traj',
                       'evaluate-grasp', 'evaluate-grasps', 'inspect-grasps')
    if validate or cmd == 'analyze-region':
        # Keep project imports off the emergency stop and observation paths.
        from pathlib import Path
        root = str(Path(__file__).resolve().parents[2])
        if root not in sys.path:
            sys.path.insert(0, root)
    if cmd == 'analyze-region':
        from shared.inspection import inspection_issue
        problem = inspection_issue(args['scan'], args.get('arm'), args.get('view_yaw_deg'),
                                   args.get('view_yaws_deg'))
        if problem:
            invalid = dict(ok=False, code='INVALID_REQUEST', message=problem, failure_phase='local_validation',
                           sent=False, executed=False, steps=[])
            return receipts.receipt(cmd, invalid) if brief else receipts.archive(invalid)
    if cmd in ('cloud', 'measure'):
        roi = args['roi']
        args['roi'] = [roi[:2], roi[2:]]
    if validate:
        from shared.rua_input import prepare
        invalid = prepare(cmd, args)
        if invalid:
            if recover:
                return invalid
            import receipts
            return receipts.receipt(cmd, invalid) if brief else receipts.archive(invalid)
    if recover:
        return receipts.recover_comparison(uid, args)
    if cmd == 'move-arc':
        args['target_xyz_mm'] = [args.pop(a) for a in 'xyz']
    if cmd == 'estop':
        args['active'] = True
    route = {'analyze-region': 'analyze_region',
             'cloud': 'get_pointcloud', 'measure': 'measure_geometry',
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
            result = send(method, route, body, timeout=8 if cmd == 'look' else 150)
            if cmd in ('compare-programs', 'preview', 'execute-program'):
                import receipts
                if cmd == 'compare-programs':
                    result = receipts.checked_comparison(args, result)
                receipts.check_tracking_evidence(args, result)
            return result
        except (ValueError, OSError, HTTPException) as exc:
            if cmd == 'compare-programs':
                # No response means no verified geometry verdict. Keep raw CLI,
                # concise CLI and SDK receipts equally ineligible for submission.
                return dict(ok=False, code='UNKNOWN', executed=None, failure_phase='transport',
                            failed_stage=route, message=f'{exc}; do not retry')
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
    if cmd == 'execute-program':
        import receipts
        receipts.check_home_evidence(args, result)
    if brief:
        return receipts.receipt(cmd, result)
    if cmd == 'analyze-region':
        return receipts.archive(result, dict(result, executed=receipts.analysis_executed(result)))
    if route.partition('?')[0] in SENSOR_ROUTES and not result.get('ok'):
        import receipts
        # These endpoints have no motion authority, even on older services
        # which only reported {ok: false, code: BUSY}. Never infer this for scans.
        result.update(executed=False, failed_stage=route.split('?')[0])
        return receipts.archive(result)
    if cmd in ('evaluate-grasp', 'evaluate-grasps', 'preview', 'compare-programs', 'inspect-grasps'):
        import receipts
        if cmd != 'inspect-grasps' and result.get('steps') == []:
            result.setdefault('executed', False)
        return receipts.archive(result)
    return result


def send(method, route, body=None, *, timeout):
    operation = route.partition('?')[0]
    sensor = operation in SENSOR_ROUTES
    # Bound loopback connection setup independently of a cold GL render. A
    # missing response is NOT evidence that a request failed to reach the server.
    conn = HTTPConnection('127.0.0.1', int(os.environ.get('PIPERX_PORT', '8000')),
                          timeout=min(2, timeout) if sensor else timeout)
    phase = 'connect'
    try:
        if sensor:
            conn.connect()
            conn.sock.settimeout(timeout)
        phase = 'send'
        conn.request(method, '/api/'+route, body, {'Content-Type': 'application/json'})
        phase = 'response'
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
                for key in ('objects', 'object_mm', 'task_success', 'task_progress', 'task_checks', 'in_box'):
                    payload.pop(key, None)
        return result
    except (OSError, HTTPException, ValueError) as exc:
        if not sensor:
            raise
        if phase == 'connect':
            code = 'CONNECT_TIMEOUT' if isinstance(exc, TimeoutError) else 'CONNECT_FAILED'
            hint = '未连接到本机仿真；检查服务、端口和本机网络访问权限'
        else:
            code = 'SENSOR_TIMEOUT' if isinstance(exc, TimeoutError) else 'SENSOR_TRANSPORT'
            hint = '未收到完整观测，不能假定原帧仍有效'
        return dict(ok=False, code=code, message=f'{hint}（{exc}）', failed_stage=operation,
                    failure_phase=phase, executed=False, sent={'connect': False, 'response': True}.get(phase))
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
