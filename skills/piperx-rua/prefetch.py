"""Local Codex UserPromptSubmit: a single simulation photo, never an action."""
import json
import os
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[2]
# Deliberately narrow: explanations, pasted logs, negations and safety commands
# must not replace the operator's current frame. Unmatched commands use the skill.
SKIP = re.compile(
    r'[?？`\n]|不要拍|别拍|不拍|不用拍|不要看|禁止|不执行|不要执行|不要操作|仅讨论|不用执行|请勿|无需|'
    r'取消|暂停|停止|急停|复位|重置|为什么|如何|怎么|能否|能不能|是否|解释|分析|排查|失败|报错|代码|'
    r'测试|修复|优化|开发|实现|举例|假如|如果|比如|延迟|耗时|性能|速度|姿态|流程|指令|命令|接口|日志|'
    r'脚本|文档|文件|目录|项目|仓库|表格|界面|数据|窗口|鼠标|键盘|回车|快捷键|'
    r'(?<![a-z])(?:stop|estop|reset|debug|test|how|why|do not|file|folder|code|git|branch|project|'
    r'cursor|mouse|tab|window|enter|key|commit|push to|video|recording|api|sdk)\b', re.I)
START = re.compile(r'^(?:\$piperx-rua\s*|(?:RUA|仿真|机械臂|机器人)[:： ]+)?'
                   r'(?:请|现在|帮我|麻烦|给我|立即|直接|用[左右]臂|[左右]臂|先|再|\s)*', re.I)
PHOTO = re.compile(r'^(?:拍照|拍张照|观察(?:一下)?(?:桌面|当前|场景|工作区)|'
                   r'看(?:一看|看|一下)(?:当前)?(?:桌面|场景|工作区|摄像头)|(?:inspect the table|take a photo)\b)', re.I)
# No noun list: this hook can only request a photo, never infer a task,
# target, part, arm or path. Ambiguous phrases fall through to the agent.
ROBOT = re.compile(r'\$piperx-rua\b|RUA[:： ]|仿真|机械臂|机器人|夹爪|[左右双]臂|桌[面上]|\b(?:robot|gripper)\b', re.I)
MOTION = re.compile(r'^(?:把|将).{1,38}(?:推|拉|拨|放|拿|取|抓|移|送|搬|夹|递|转|装|插|立|抬|挂)|'
                    r'^(?:推|拉|拨|按|抓|夹|拿|拾起|放|搬|移动|取出|整理|递给|旋转|装|插|抬|挂|归位|回到|从)|'
                    r'^(?:pick up|place|move|grab|push|pull|rotate|slide|press|insert)\b', re.I)
PHYSICAL = re.compile(
    r'^(?:抓取|抓住|拿起|夹住|夹取|拾起|依次按|递给|从.{1,20}(?:拿|取|抓|夹))\S+|'
    r'^(?:(?:把|将).{1,38})?(?:推|拉|拨|放|拿|取|抓|移|送|搬|夹|递|抬|插|装|挂)(?:起|住|到|进|出|入|回|上|下|给)\S*|'
    r'^(?:pick up|grab)\s+\S+|^(?:place|move|push|pull|slide|insert)\s+.{1,36}\s+(?:on|in|into|onto|under|beside)\s+\S+', re.I)


def matches(prompt):
    text = prompt.strip()
    if not 1 <= len(text) <= 120 or SKIP.search(text) or text.startswith('[RUA_FRAME '):
        return False
    command = START.sub('', text, count=1)
    return bool(PHOTO.match(command) or PHYSICAL.match(command) or
                (ROBOT.search(text) and MOTION.match(command)))


def look():
    # Do not inject arbitrary HTTP response text into developer context or
    # attach arbitrary local files. Only accept this project's expected PNGs.
    from cli import send
    from http.client import HTTPException
    try:
        result = send('GET', 'look', timeout=3)
        if result.get('ok') is not True or result.get('busy') is not False or result.get('estop') is not False:
            code = result.get('code')
            known = ('BUSY', 'ESTOP_ACTIVE', 'SENSOR_ERROR', 'UNSUPPORTED', 'CONNECT_TIMEOUT',
                     'CONNECT_FAILED', 'SENSOR_TIMEOUT', 'SENSOR_TRANSPORT')
            return {'code': code if code in known else 'UNAVAILABLE'}
        uid = result['frame_id']
        if not re.fullmatch('[a-f0-9]{32}', uid) or result.get('code') != 'OK':
            raise ValueError
        frame = dict(code='OK', frame_id=uid, busy=False, estop=False)
        mode = result.get('control_mode')
        if mode not in ('manual', 'skydive'):
            raise ValueError
        frame['control_mode'] = mode
        runtime, enabled = result.get('runtime'), result.get('motion_enabled')
        if runtime not in ('sim', 'shadow') or type(enabled) is not bool or (runtime == 'shadow' and enabled):
            raise ValueError
        frame.update(runtime=runtime, motion_enabled=enabled)
        grip = result.get('grip_state')
        if grip is not None:
            allowed = ('empty', 'holding', 'contact', 'unknown')
            if (not isinstance(grip, dict) or type(grip.get('same_load')) is not bool or
                    any(grip.get(a) not in allowed for a in ('left', 'right'))):
                raise ValueError
            frame['grip_state'] = {k: grip[k] for k in ('left', 'right', 'same_load')}
        for key, name in [('grid_path', 'head_overview_grid.png'), ('head_path', 'head_overview.png'),
                          ('side_path', 'table_side.png')]:
            path = Path(result[key])
            if not path.is_absolute() or path.anchor != ROOT.anchor or any(
                    not re.fullmatch(r'[\w. -]+', part) for part in path.parts[1:]):
                raise ValueError
            folder = path.parents[2]
            if (folder != ROOT / 'logs' and not folder.is_relative_to(ROOT / '.tmp')) or '..' in path.parts:
                raise ValueError
            if path != folder / 'observations' / uid / name or path.resolve() != path or not path.is_file():
                raise ValueError
            frame[key] = str(path)
        return frame
    except (OSError, ValueError, TypeError, AttributeError, KeyError, IndexError, HTTPException):
        return {'code': 'UNAVAILABLE'}


def main():
    try:
        if os.environ.get('PIPERX_SESSION') == 'dev':
            return
        event = json.load(sys.stdin.buffer)
        if (event.get('hook_event_name') != 'UserPromptSubmit' or event.get('permission_mode') == 'plan'
                or not matches(event['prompt']) or not Path(event['cwd']).resolve().is_relative_to(ROOT)):
            return
    except (OSError, ValueError, TypeError, AttributeError, KeyError):
        return
    frame = look()
    text = 'RUA_FRAME ' + json.dumps(frame, ensure_ascii=False, separators=(',', ':'))
    print(json.dumps({'hookSpecificOutput': {'hookEventName': 'UserPromptSubmit', 'additionalContext': text}}))


if __name__ == '__main__':
    main()
