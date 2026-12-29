"""Prompt admission only: neither entry point can reach the camera."""
import importlib
import io
import json
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest


@pytest.fixture
def entry(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / 'skills' / 'piperx-rua'))
    hook = importlib.import_module('prefetch')
    launcher = importlib.import_module('launch')
    look = Mock(return_value={'code': 'BUSY'})
    monkeypatch.setattr(hook, 'look', look)
    monkeypatch.setattr(launcher, 'look', look)
    monkeypatch.delenv('PIPERX_SESSION', raising=False)
    return hook, launcher, look


def submit(hook, monkeypatch, prompt, **event):
    payload = dict(hook_event_name='UserPromptSubmit', cwd=str(hook.ROOT), prompt=prompt) | event
    monkeypatch.setattr(sys, 'stdin', SimpleNamespace(buffer=io.BytesIO(json.dumps(payload).encode())))
    hook.main()


@pytest.mark.parametrize('prompt', [
    '拍照入口', '看看桌面的快捷方式', '把函数移到另一模块', '抓取调试信息',
    '把 src/main.py 移到 lib', 'grab the API日志', 'move tests into src', '抓取网页内容',
    '将预拍逻辑移到新模块', '把 README 移到 docs', 'move function into module', '取得机器人状态', '抓取最近的消息',
    '把它放到边上，先等等', '抓取它但别真的动', '拿起它但暂不操作', 'grab it without taking a photo',
    '抓取它但不进行实动', '抓取它并未授权', 'pick up the part but don’t execute', 'grab it and dont move',
    '把「拿起它」放到开头', '拿起“样例”', 'grab "the part"',
    '把`拿起它`放在开头', '抓取它\r拿起它', '抓取它\u2028拍照', '抓取它\n拍照',
    '拿起它然后停下', '抓住它Ｅ－ＳＴＯＰ', '抓取它ESTOP_ACTIVE', 'grab it then press Esc',
    '左臂旋转后急停', '拿起它后请ESTOP立即制动', 'grab it if possible', 'grab it then halt',
    '抓取它的原理', '拿起它这句话的含义', '抓取它仅用于演示', 'grab it as a dry   run',
    '把它放进容器只说思路', '拿起它我说的是例子',
    '拿起它是什么意思', '把它放回去可以吗', '抓住它只是举例', 'grab it and explain',
    'RUA：抓取它，复述这句话', '$piperx-rua 拍照，另存一份', '拿起它？', '[RUA_FRAME {}] 拍照',
])
def test_ambiguous_prompts_never_capture_through_either_entry(entry, monkeypatch, capsys, prompt):
    hook, launcher, look = entry
    submit(hook, monkeypatch, prompt)
    with pytest.raises(ValueError):
        launcher.command('codex.exe', 'robot', prompt)
    look.assert_not_called()
    assert not capsys.readouterr().out


@pytest.mark.parametrize('prompt', [
    '帮我看看桌面。', '拍照', '请用右臂抓住 Ω-12', '左臂旋转 12.5°', 'RUA：拉开前方机构',
    '$piperx-rua 把未命名件移到标线旁', '从凹槽里取出连接片', '依次按蓝色按钮和橙色按钮',
    '把不规则件移到左边', '把两个零件分别放入中间位置', 'RUA：按前面的开关', '用左臂抓住物体，然后旋转半圈',
    '先拿起异形件，再放入容器！', 'pick up the unknown part', 'place the washer onto the post',
    'take a photo of the workspace',
])
def test_direct_prompt_emits_one_result_without_prompt_or_retry(entry, monkeypatch, capsys, prompt):
    hook, _, look = entry
    submit(hook, monkeypatch, prompt)
    look.assert_called_once_with()
    output = json.loads(capsys.readouterr().out)['hookSpecificOutput']
    assert output['hookEventName'] == 'UserPromptSubmit'
    assert output['additionalContext'] == 'RUA_FRAME {"code":"BUSY"}'


def test_launcher_attachment_does_not_trigger_another_capture(entry, monkeypatch, capsys):
    hook, launcher, look = entry
    look.return_value = dict(code='OK', frame_id='mock', grid_path='grid')
    args = launcher.command('codex.exe', 'robot', '抓取未知件')
    assert args[args.index('-i') + 1] == 'grid'
    submit(hook, monkeypatch, args[-1])
    look.assert_called_once_with()
    assert not capsys.readouterr().out


def test_direct_words_do_not_override_nonoperational_context(entry, monkeypatch, capsys):
    hook, _, look = entry
    for event in ({'permission_mode': 'plan'}, {'permission_mode': ' PLAN '}, {'cwd': ''},
                  {'cwd': str(hook.ROOT.parent)}, {'hook_event_name': 'SessionStart'}):
        submit(hook, monkeypatch, '拍照', **event)
    for mode in ('dev', ' DEV '):
        monkeypatch.setenv('PIPERX_SESSION', mode)
        submit(hook, monkeypatch, '拍照')
    look.assert_not_called()
    assert not capsys.readouterr().out
