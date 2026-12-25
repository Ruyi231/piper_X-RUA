"""Optional interactive Codex CLI: pre-attach a fresh photo for robot tasks."""
import argparse
import json
import os
import shutil
import subprocess
import sys

from prefetch import ROOT, look, matches


def command(executable, mode, prompt):
    args = [executable, '-C', str(ROOT), '-c', 'model_reasoning_effort=' + ('low' if mode == 'robot' else 'high')]
    if mode == 'robot':
        if not matches(prompt):
            raise ValueError('请使用简短明确的仿真观察或抓放指令。急停请直接按 ESC 或运行 cli.py estop。')
        frame = look()
        if frame['code'] != 'OK':
            raise ValueError('RUA: ' + frame['code'])
        args.extend(['-i', frame['grid_path']])
        metadata = json.dumps(frame, ensure_ascii=False, separators=(',', ':'))
        prompt = f"[RUA_FRAME {metadata}] 已附网格图。按 $piperx-rua 使用本帧。\n{prompt}"
    else:
        prompt = '仅开发，不操作现场仿真。\n' + prompt
    return [*args, '--', prompt]


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('robot', 'dev'))
    parser.add_argument('prompt')
    options = parser.parse_args()
    executable = shutil.which('codex.exe')
    if not executable:
        sys.exit('codex.exe not found on PATH')
    try:
        args = command(executable, options.mode, options.prompt)
    except ValueError as exc:
        sys.exit(str(exc))
    sys.exit(subprocess.call(args, cwd=ROOT, env=dict(os.environ, PIPERX_SESSION=options.mode)))
