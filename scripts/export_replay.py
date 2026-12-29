"""Render a sealed take as one silent dashboard AVI, offline, without starting a driver."""
import argparse
import json
import math
import os
from pathlib import Path
from shutil import disk_usage
from tempfile import TemporaryDirectory

from playwright.sync_api import Error as BrowserError, sync_playwright

from backend.mjpeg_avi import AviWriter
from backend.recording_store import ID, MAX_BYTES, MAX_SECONDS, RESERVE
from frontend.browser import launch_browser


ROOT = Path(__file__).resolve().parents[1]
WIDTH, HEIGHT = 1280, 720


def interval(duration, start, end, fps):
    if type(duration) is not int or not 0 < duration <= (MAX_SECONDS + 2)*1000:
        raise ValueError('无有效的录制时长')
    if not all(0 <= t <= duration/1000 for t in (start, end if end is not None else 0)):
        raise ValueError('起止秒数不能超出录制范围')
    begin = round(start*1000)
    stop = duration if end is None else round(end*1000)
    if not (0 <= begin < stop <= duration and type(fps) is int and 1 <= fps <= 15):
        raise ValueError('检查起止秒数和帧率；片段不能超出录制范围')
    return begin, stop


def save_movie(page, target, begin, stop, fps):
    """Bound memory to one screenshot. The final name never points to a partial movie."""
    if target.exists():
        raise FileExistsError(f'不覆盖已有文件：{target}')
    target.parent.mkdir(parents=True, exist_ok=True)
    count = math.ceil((stop-begin)*fps/1000)
    with TemporaryDirectory(prefix='.render-', dir=target.parent) as tmp:
        draft = Path(tmp)/'dashboard.avi'
        writer = AviWriter(draft, WIDTH, HEIGHT)
        try:
            for i in range(count):
                if i % (fps*5) == 0 and disk_usage(tmp).free < RESERVE:
                    raise OSError('磁盘需预留 1 GiB')
                ms = begin + i*1000 // fps
                page.evaluate("""ms => {
                    renderTime(ms, true);
                    document.querySelector('.stageJump.active')?.scrollIntoView({block:'nearest'});
                }""", ms)
                page.wait_for_function("""() => !pendingDraw && cloudSlot.ready() &&
                    cameras.every(c => c.frame.ready())""")
                image = page.screenshot(type='jpeg', quality=86, animations='disabled')
                offset, size = writer.append(image)
                if offset + size + 16*(i+1) + 9 > MAX_BYTES:
                    raise ValueError('合成文件上限 768 MiB，请缩短片段或降低帧率')
        finally:
            writer.close(fps)
        # Windows rename refuses to replace existing files, including a file
        # created while we rendered. POSIX needs link for that guarantee.
        if os.name == 'nt':
            draft.rename(target)
        else:
            os.link(draft, target)
    return count


def export(folder, *, start=0., end=None, fps=12):
    folder = folder.resolve(strict=True)
    if any(not p.is_file() or p.resolve() != p for p in folder.iterdir()):
        raise ValueError('请只选一条已封口的录像目录，目录中不能含子目录或链接')
    index = folder/'summary.json'
    if index.stat().st_size > 8192:
        raise ValueError('录制索引过大')
    info = json.loads(index.read_bytes())
    uid = info.get('id') if isinstance(info, dict) else None
    if not isinstance(uid, str) or not ID.fullmatch(uid) or info.get('status') not in ('ready', 'limited'):
        raise ValueError('没有可导出的封口录像')
    begin, stop = interval(info.get('duration_ms'), start, end, fps)
    target = ROOT/'logs'/'exports'/f'{uid}-{begin}-{stop}-{fps}fps.avi'
    if target.exists():
        raise FileExistsError(f'不覆盖已有文件：{target}')
    viewer = ROOT/'frontend'/'replay.html'
    with sync_playwright() as pw:
        browser = launch_browser(pw)
        try:
            page = browser.new_page(offline=True, accept_downloads=False, service_workers='block',
                                    viewport={'width': WIDTH, 'height': HEIGHT}, device_scale_factor=1)
            page.set_default_timeout(12000)
            page.goto(viewer.as_uri())
            page.set_input_files('#folder', folder)
            page.wait_for_function("() => take && !document.querySelector('main').hidden")
            if not page.evaluate('() => Object.values(take.cameras).some(c => c.length)'):
                raise ValueError('没有可合成的视频帧')
            if page.evaluate('() => [take.id, take.duration_ms]') != [uid, info['duration_ms']]:
                raise ValueError('录制目录和清单不一致')
            page.add_style_tag(content="""
                .history, #refresh, .avi, .expand, .hint, .tools, #timingOpen, #chartToggle, #ply {display:none;}
                .transport { grid-template-columns:auto minmax(0, 1fr); }
                .player, #speed { display:none; }
            """)
            page.evaluate("""() => {
                document.querySelector('h1 span').textContent = '任务回放';
                document.querySelector('#chartToggle:enabled')?.click();
                return document.fonts.ready.then(() => true);
            }""")
            count = save_movie(page, target, begin, stop, fps)
        finally:
            browser.close()
    return dict(file=str(target), start_ms=begin, end_ms=stop, fps=fps, frames=count)


def main():
    parser = argparse.ArgumentParser(description='只读本地录像；离线合成四路画面、点云、候选轨迹和反馈。')
    parser.add_argument('folder', type=Path, help='包含 summary.json 的单条录像目录')
    parser.add_argument('--start', type=float, default=0., help='起点（秒），默认 0')
    parser.add_argument('--end', type=float, help='终点（秒），默认片尾')
    parser.add_argument('--fps', type=int, choices=range(1, 16), default=12)
    args = parser.parse_args()
    if os.name == 'nt' and (ROOT.drive.upper() != 'D:' or any(
            Path(os.environ.get(key, '')).drive.upper() != 'D:' for key in ('TEMP', 'TMP'))):
        parser.error('请在 D 盘项目目录先执行 . .\\env.ps1')
    try:
        print(json.dumps(export(**vars(args)), ensure_ascii=False))
    except (OSError, ValueError, BrowserError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
