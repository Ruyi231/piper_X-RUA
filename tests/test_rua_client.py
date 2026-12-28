"""The JSON pipe must work with both native Windows and UTF-8 callers."""
import json
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

SKILL = Path(__file__).resolve().parents[1] / 'skills' / 'piperx-rua'


@pytest.mark.parametrize('encoding', ['gbk', 'utf-8', None])
def test_redirected_cli_round_trips_localized_receipts(tmp_path, encoding):
    # Run the actual entrypoint against an isolated archive, without HTTP.
    folder = tmp_path/'skills'/'piperx-rua'
    folder.mkdir(parents=True)
    for name in ('cli.py', 'receipts.py'):
        shutil.copyfile(SKILL/name, folder/name)
    archive = tmp_path/'logs'/'rua'
    archive.mkdir(parents=True)
    uid = 'a'*32
    row = dict(code='SELF_COLLISION', message='航点 0: 指杆与掌部碰撞，间隙 −1.4 mm', path='D:/相机/图📷.png')
    (archive/f'{uid}.json').write_text(json.dumps(dict(evaluations=[row]), ensure_ascii=False), encoding='utf8')
    process = subprocess.run([sys.executable, '-B', str(folder/'cli.py'), 'diagnostics', uid,
                              '--section', 'evaluations'], encoding=encoding, capture_output=True,
                             text=True, timeout=10, check=True)
    assert process.stdout.isascii() and not process.stderr
    assert json.loads(process.stdout)['result'] == [row]
