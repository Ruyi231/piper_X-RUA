"""Fast path: prompt filter, actual hook subprocess, admission and one-click grasp."""
from concurrent.futures import ThreadPoolExecutor
import importlib
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from threading import Event
from time import perf_counter

from PIL import Image
import pytest

from backend.app import create_app
from tests.live import service
from tests.test_api import BlockingDriver, MOVE, serve
from tests.test_skills import cli, legacy_grasp
from tests.test_tidy import pixels

ROOT = Path(__file__).resolve().parents[1]
SKILL = ROOT / 'skills' / 'piperx-rua'


@pytest.fixture
def rua(monkeypatch):
    monkeypatch.syspath_prepend(str(SKILL))
    return importlib.import_module('launch'), importlib.import_module('prefetch')


def test_direct_task_filter_and_launcher(rua, monkeypatch):
    launch, hook = rua
    assert (SKILL/'SKILL.md').read_bytes() == (ROOT/'.agents/skills/piperx-rua/SKILL.md').read_bytes()
    for text in ('把黄色罐头放进木盒', '请用右臂抓住杯子把手', '帮我看看桌面', '拍照',
                 '把圆盘推到绿色圆圈', '将滑块拨到终点', '依次按蓝色按钮和橙色按钮', '从盒里拿出黄罐', 'RUA：将红色方块移到左边', 'pick up the mug'):
        assert hook.matches(text), text
    for text in ('急停', '不要拍照', '把罐头放进木盒为什么失败', '帮我优化抓取', '抓取姿态可以控制吗？',
                 '请解释一下', '把罐头放进盒子，不要执行', '看看桌面\n然后停止', '分析拍照耗时',
                 '把文件移到目录', 'move a file', '移动代码文件', '整理开发文档', '如何把积木放进盒子', '把黄罐放进盒子，急停'):
        assert not hook.matches(text), text
    monkeypatch.setattr(launch, 'look', lambda: pytest.fail('dev must not photograph'))
    args = launch.command('codex.exe', 'dev', '分析抓取代码')
    assert 'model_reasoning_effort=high' in args and '-i' not in args
    monkeypatch.setattr(launch, 'look', lambda: {'code': 'BUSY'})
    with pytest.raises(ValueError, match='BUSY'):
        launch.command('codex.exe', 'robot', '看看桌面')
    monkeypatch.setattr(launch, 'look', lambda: dict(code='OK', frame_id='abc', grid_path='grid',
                                                    head_path='rgb', side_path='side'))
    args = launch.command('codex.exe', 'robot', '拍照')
    assert 'model_reasoning_effort=low' in args and args.count('-i') == 1
    assert args[args.index('-i') + 1] == 'grid'
    assert 'rgb' in args[-1] and 'side' in args[-1]
    assert 'abc' in args[-1] and not hook.matches(args[-1])


def test_photo_filter_does_not_need_a_catalogue_or_plan_a_motion(rua):
    _, hook = rua
    for text in ('把未命名的异形件移到标线旁', '抓取紫色 Ω-12', '从凹槽里取出连接片',
                 '左臂旋转半圈', 'RUA：拉开前方机构', 'pick up the unknown part',
                 'place the washer onto the post'):
        assert hook.matches(text), text
    for text in ('整理项目', '按下回车', '将窗口移到屏幕左侧', 'push to git', '拿起东西为什么失败',
                 '请不要移动机械臂', '录制任务视频', 'Piper X RUA 路径规划', 'move cursor into tab'):
        assert not hook.matches(text), text


def test_hook_propagates_only_valid_runtime_authority(rua, monkeypatch, tmp_path):
    _, hook = rua
    uid = 'f'*32
    folder = tmp_path/'logs'/'observations'/uid
    folder.mkdir(parents=True)
    reply = dict(ok=True, busy=False, estop=False, code='OK', frame_id=uid, control_mode='manual')
    for key, name in [('grid_path', 'head_overview_grid.png'), ('head_path', 'head_overview.png'),
                      ('side_path', 'table_side.png')]:
        (folder/name).touch()
        reply[key] = str(folder/name)
    monkeypatch.setattr(hook, 'ROOT', tmp_path)
    monkeypatch.setattr(importlib.import_module('cli'), 'send', lambda *a, **kw: reply)
    assert hook.look()['code'] == 'UNAVAILABLE'
    reply.update(runtime='shadow', motion_enabled=False)
    frame = hook.look()
    assert frame['code'] == 'OK' and frame['runtime'] == 'shadow' and frame['motion_enabled'] is False
    reply.update(grip_state=dict(left='holding', right='contact', same_load=False, extra='untrusted'))
    assert hook.look()['grip_state'] == dict(left='holding', right='contact', same_load=False)
    reply['grip_state']['left'] = 'untrusted'
    assert hook.look()['code'] == 'UNAVAILABLE'
    reply.pop('grip_state')
    for runtime, enabled in [('shadow', True), ('real', True), ('sim', 'true')]:
        reply.update(runtime=runtime, motion_enabled=enabled)
        assert hook.look()['code'] == 'UNAVAILABLE'


def test_look_admission_and_stop(tmp_path):
    driver = BlockingDriver()
    entered, release = Event(), Event()

    def capture(cameras):
        assert cameras == ('head_overview', 'table_side')
        entered.set()
        assert release.wait(4)
        return {}, {'frame_id': 'dummy'}

    driver.capture_observation = capture
    driver.save_observation = lambda *_, **kw: {'cameras': {'head_overview': {'rgb_path': '', 'grid_path': ''},
                                                        'table_side': {'rgb_path': ''}}, 'frame_id': 'dummy',
                                          'left': {'jaw_mm': 80}, 'right': {'jaw_mm': 90}}
    with serve(create_app(driver, tmp_path/'episodes')) as http, ThreadPoolExecutor(1) as pool:
        moving = pool.submit(http.post, '/api/step', json=MOVE)
        try:
            assert driver.entered.wait(3)
            reject = http.get('/api/look').json()
            assert reject['code'] == 'BUSY' and reject['busy'] and not entered.is_set()
        finally:
            driver.release.set()
        assert moving.result().json()['ok']
        pending = pool.submit(http.get, '/api/look')
        try:
            assert entered.wait(3)
            assert http.post('/api/step', json=MOVE).json()['code'] == 'BUSY'
            assert http.get('/api/look').json()['code'] == 'BUSY'
            assert http.post('/api/estop', json={'active': True}).json()['ok']
        finally:
            release.set()
        response = pending.result().json()
        assert response['code'] == 'ESTOP_ACTIVE' and response['estop'] and 'frame_id' not in response
        assert not http.get('/api/state').json()['busy']
        assert http.get('/api/look').json()['code'] == 'ESTOP_ACTIVE'


def run_hook(http, text, mode='robot'):
    setup = json.loads((ROOT/'.codex/hooks.json').read_text(encoding='utf8'))
    command = setup['hooks']['UserPromptSubmit'][0]['hooks'][0]['command'].split()
    # Exercise the hook even in relocated copies of the project, without
    # invoking a shell or executing arbitrary commands from a config file.
    assert command[1:-1] == ['-B', '-E', '-s', '-S', '-X', 'utf8']
    assert command[-1].endswith('/skills/piperx-rua/prefetch.py')
    event = dict(hook_event_name='UserPromptSubmit', cwd=str(ROOT), prompt=text)
    p = subprocess.run([sys.executable, *command[1:-1], SKILL/'prefetch.py'], timeout=5,
                       input=json.dumps(event, ensure_ascii=False), capture_output=True, encoding='utf8',
                       env=dict(os.environ, PIPERX_SESSION=mode, PIPERX_PORT=str(http.base_url.port)))
    assert p.returncode == 0, p.stderr
    if p.stdout:
        output = json.loads(p.stdout)['hookSpecificOutput']
        assert output['hookEventName'] == 'UserPromptSubmit'
        return json.loads(output['additionalContext'].removeprefix('RUA_FRAME '))


def test_prefetch_to_tidy_one_capture():
    (ROOT/'.tmp').mkdir(exist_ok=True)
    with TemporaryDirectory(dir=ROOT/'.tmp') as temp:
        check_capture(Path(temp))


def check_capture(tmp_path):
    with service(tmp_path/'episodes') as (http, _):
        assert run_hook(http, '为什么还没拍照') is None
        assert run_hook(http, '看看桌面', mode='dev') is None
        full = cli(http, 'observe', '--grid')
        quick = cli(http, 'look')
        assert quick['ok'] and not quick['busy'] and not quick['estop'] and quick['jaw_mm']['left'] > 99
        assert len(json.dumps(quick)) < len(json.dumps(full)) / 2
        assert 'cameras' not in quick and 'objects' not in quick
        t = perf_counter()
        photo = run_hook(http, '把橙色积木放入木盒')
        print('look ms', quick['capture_ms'], 'hook wall ms', round((perf_counter()-t)*1000, 1),
              'JSON chars', len(json.dumps(full)), len(json.dumps(quick)))
        assert photo['code'] == 'OK' and photo['control_mode'] == quick['control_mode'], photo
        assert photo['runtime'] == 'sim' and photo['motion_enabled'] is True
        for key in ('head_path', 'grid_path', 'side_path'):
            with Image.open(photo[key]) as im:
                assert im.size == (640, 480)
        assert len(list(Path(photo['head_path']).parent.glob('*.png'))) == 3
        assert photo['frame_id'] != quick['frame_id']
        target, dest = pixels({'cameras': {'head_overview': {'rgb_path': photo['head_path']}}}, 'cube')
        request = dict(frame_id=quick['frame_id'], target_uv=target, destination_uv=dest)
        assert http.post('/api/tidy_item', json=request).json()['code'] == 'STALE_FRAME'
        result = legacy_grasp(http, 'tidy_item', brief=True, scan='auto', frame_id=photo['frame_id'],
                              target_uv=target, destination_uv=dest)
        assert result['ok'] and result['confirmed'] and result['executed']
        assert Path(result['image']).is_file() and result['arm'] in ('left', 'right')
        detail = cli(http, 'diagnostics', result['diagnostics_id'])['result']
        assert detail['verification']['head_path'] == result['image'] and detail['steps']
        assert cli(http, 'diagnostics', result['diagnostics_id'], '--section', 'steps')['result'] == detail['steps']
        sizes = [len(json.dumps(r, ensure_ascii=False, separators=(',', ':')).encode()) for r in (detail, result)]
        print('full vs brief bytes', sizes)
        assert sizes[1] < sizes[0] / 3
        cli(http, 'estop')
        assert run_hook(http, '看看桌面') == {'code': 'ESTOP_ACTIVE'}
    log = json.loads(next((tmp_path/'episodes').glob('*.json')).read_text(encoding='utf8'))
    assert [e['action'] for e in log['steps']] == ['observe', 'look', 'look', 'tidy_item', 'tidy_item', 'estop', 'look']
    assert '把橙色积木' not in str(log)
