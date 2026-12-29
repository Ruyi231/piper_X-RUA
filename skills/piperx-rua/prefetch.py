"""Local Codex UserPromptSubmit: a single simulation photo, never an action."""
import json
import os
from pathlib import Path
import re
import sys
import unicodedata

ROOT = Path(__file__).resolve().parents[2]
# Every clause must be a plain imperative. Quotes, paths, code, questions and
# newlines are not part of this grammar. A false positive invalidates a frame.
PLAIN = re.compile(r'(?:[\w +°%、-]|(?<=\d)\.(?=\d))+')
TRANSFER = r'[推拉拨放拿取抓移送搬夹递抬插装挂]'
# Check vetoes across the entire prompt, including mixed Chinese/English.
# Match negated predicates rather than rejecting any adjective containing 不.
SKIP = re.compile(
    rf'[勿禁停]|(?<!分)别|[但先暂并]不|不 *(?:[要用需必能可许准得是会想再做动拍看实]|执行|操作|{TRANSFER}|$)|'
    r'无需|取消|复位|重置|授权|权限|[仅只](?:[是作做想说需]|用于)|'
    r'[吗么呢例]|[如为]何|[能是]否|如果|[假比]如|解释|说明|分析|讨论|引用|原理|含义|'
    r'排[查障]|失败|报错|[测调]试|修复|优化|开发|实现|重构|延迟|耗时|性能|速度|姿态|流程|[指命]令|'
    r'函数|模块|代码|接口|日志|脚本|文[档件]|目录|项目|仓库|网页|消息|表格|界面|数据|窗口|鼠标|键盘|回车|快捷键|'
    r'(?<![a-z])(?:(?:e[-_ ]?)?stop|esc|reset|cancel|pause|abort|halt|no|not|dont|never|without|dry run|'
    r'if|how|why|explain|example|dev|debug|tests?|files?|folder|code|logs?|docs?|readme|function|module|data|'
    r'git|branch|project|cursor|mouse|tab|window|enter|key|commit|video|recording|api|sdk)(?![a-z])', re.I)
START = re.compile(r'^(?:\$piperx-rua:?|(?:RUA|仿真|机械臂|机器人)[: ]+)?'
                   r'(?:请|现在|帮我|麻烦|给我|立即|直接|用?[左右双]臂|先|再|然后| |please )*', re.I)
PHOTO = re.compile(r'(?:拍张?照(?:片|给我看|看看)?|(?:拍照)?(?:观察(?:一下)?|看(?:一看|看|一下))'
                   r'(?:当前|(?:当前)?(?:桌面|场景|工作区|摄像头|画面)))吧?|'
                   r'take a photo|(?:inspect|take a photo of) the (?:table|workspace|scene)', re.I)
# Recognize phrasing, not objects. Less specific verbs need robot context.
ROBOT = re.compile(r'\$piperx-rua|RUA[: ]|仿真|机械臂|机器人|夹爪|[左右双]臂|桌[面上]|\b(?:robot|gripper)\b', re.I)
LIFT = r'(?:pick up|grab)'
PLACE = r'(?:place|move|push|pull|slide|insert)'
MOTION = re.compile(rf'[把将从].+(?:{TRANSFER}|[转立])|[推拉拨按抓夹拿放搬装插抬挂]|拾起|移动|取出|整理|递给|旋转|归位|回到|'
                    rf'(?:{LIFT}|{PLACE}|rotate|press)\b', re.I)
PHYSICAL = re.compile(
    rf'(?:[把将].+)?{TRANSFER}[起住到进出入回上下给]|(?:[抓夹]取|拾起|依次按|从.+[拿取抓夹]) ?\S|'
    rf'{LIFT} \S|{PLACE} .+ (?:on|in|into|onto|under|beside) \S', re.I)


def matches(prompt):
    if not isinstance(prompt, str) or not 1 <= len(prompt.strip()) <= 120:
        return False
    text = re.sub(' +', ' ', unicodedata.normalize('NFKC', prompt.strip())).rstrip('。!.')
    if not text.isprintable() or SKIP.search(text):
        return False
    robot = ROBOT.search(text)
    for clause in re.split(r'[,;。!]', text):
        command = START.sub('', clause.strip(), count=1)
        if not PLAIN.fullmatch(command) or not (
                PHOTO.fullmatch(command) or PHYSICAL.match(command) or (robot and MOTION.match(command))):
            return False
    return True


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
        if os.environ.get('PIPERX_SESSION', '').strip().lower() == 'dev':
            return
        event = json.load(sys.stdin.buffer)
        cwd = Path(event['cwd'])
        if (event.get('hook_event_name') != 'UserPromptSubmit'
                or event.get('permission_mode', '').strip().lower() == 'plan'
                or not matches(event['prompt']) or not cwd.is_absolute() or not cwd.resolve().is_relative_to(ROOT)):
            return
    except (OSError, ValueError, TypeError, AttributeError, KeyError):
        return
    frame = look()
    text = 'RUA_FRAME ' + json.dumps(frame, ensure_ascii=False, separators=(',', ':'))
    print(json.dumps({'hookSpecificOutput': {'hookEventName': 'UserPromptSubmit', 'additionalContext': text}}))


if __name__ == '__main__':
    main()
