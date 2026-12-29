"""Render a sealed take as one silent dashboard AVI, offline, without starting a driver."""
import argparse
import json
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


def review_timeline(begin, stop, fps, moments, *, include_last=False):
    """Merge extra one-second holds without changing the ordinary media clock."""
    if any(type(t) is not int or t < 0 or (i and t < moments[i-1]) for i, t in enumerate(moments)):
        raise ValueError('关键帧时间不合法')
    end = stop + int(include_last)
    current = 0
    for index, ms in enumerate(moments):
        if ms < begin:
            continue
        if ms >= end:
            break
        while (tick := begin + current*1000//fps) < min(stop, ms):
            yield tick, 1
            current += 1
        yield dict(index=index, ms=ms), fps
    while (tick := begin + current*1000//fps) < stop:
        yield tick, 1
        current += 1


def save_movie(page, target, begin, stop, fps, *, moments=(), include_last=False):
    """Bound memory to one screenshot. The final name never points to a partial movie."""
    if target.exists():
        raise FileExistsError(f'不覆盖已有文件：{target}')
    target.parent.mkdir(parents=True, exist_ok=True)
    count = 0
    with TemporaryDirectory(prefix='.render-', dir=target.parent) as tmp:
        draft = Path(tmp)/'dashboard.avi'
        writer = AviWriter(draft, WIDTH, HEIGHT)
        try:
            for instant, copies in review_timeline(begin, stop, fps, moments, include_last=include_last):
                page.evaluate("""instant => {
                    const tag = document.querySelector('#reviewFlag');
                    if (typeof instant === 'number') {
                        if (tag) tag.hidden = true;
                        renderTime(instant, true);
                        document.querySelector('.stageJump.active')?.scrollIntoView({block:'nearest'});
                    } else {
                        const title = goMoment(instant.index);
                        if (!title || instant.ms !== position) throw new Error('关键帧定位失败');
                        tag.textContent = '复盘定格 1 s · ' + title;
                        tag.hidden = false;
                    }
                }""", instant)
                page.wait_for_function("""() => !pendingDraw && cloudSlot.ready() &&
                    cameras.every(c => c.frame.ready())""")
                if isinstance(instant, dict):
                    # A decoded mask changes both the selected pose and
                    # summary height. Measure it only once rendering is idle.
                    page.evaluate("""() => {
                        const detail = document.querySelector('#detail');
                        detail.scrollTop = 0;
                        const note = detail.querySelector('.rayNote,.measurement,.loadSummary');
                        if (!note) return;
                        const pane = detail.getBoundingClientRect(), box = note.getBoundingClientRect();
                        detail.scrollTop = Math.max(0, Math.min(box.top-pane.top-4, box.bottom-pane.bottom+6));
                    }""")
                image = page.screenshot(type='jpeg', quality=86, animations='disabled')
                # Reuse one still, but charge every copy to the same AVI limits.
                for _ in range(copies):
                    if count % (fps*5) == 0 and disk_usage(tmp).free < RESERVE:
                        raise OSError('磁盘需预留 1 GiB')
                    offset, size = writer.append(image)
                    count += 1
                    if offset + size + 16*count + 9 > MAX_BYTES:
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


def export(folder, *, start=0., end=None, fps=12, review=False):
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
    suffix = '-review' if review else ''
    target = ROOT/'logs'/'exports'/f'{uid}-{begin}-{stop}-{fps}fps{suffix}.avi'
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
                .history, #refresh, .avi, .expand, .hint, .tools, #storyOpen, #timingOpen, #chartToggle, #ply, #moments {display:none;}
                #reviewFlag { background:#fff0dc; color:#8b4614; padding:6px 12px; border-radius:6px;
                  margin-left:auto; font-weight:700; white-space:nowrap; overflow:hidden; text-overflow:ellipsis; }
                .transport { grid-template-columns:auto minmax(0, 1fr); }
                .player, #speed { display:none; }
            """)
            page.evaluate("""() => {
                document.querySelector('h1 span').textContent = '任务回放';
                document.querySelector('#chartToggle:enabled')?.click();
                return document.fonts.ready.then(() => true);
            }""")
            moments = []
            if review:
                moments = page.evaluate("""() => {
                    document.querySelector('h1 span').textContent = '关键帧复盘';
                    const flag = document.createElement('span');
                    flag.id = 'reviewFlag';
                    flag.hidden = true;
                    document.querySelector('.topbar').append(flag);
                    return take.moments.map(m=>m.t_ms);
                }""")
            count = save_movie(page, target, begin, stop, fps, moments=moments,
                               include_last=stop == info['duration_ms'])
        finally:
            browser.close()
    result = dict(file=str(target), start_ms=begin, end_ms=stop, fps=fps, frames=count)
    if review:
        result['freeze_seconds'] = (count - ((stop-begin)*fps+999)//1000)//fps
    return result


def main():
    parser = argparse.ArgumentParser(description='只读本地录像；离线合成四路画面、点云、候选轨迹和反馈。')
    parser.add_argument('folder', type=Path, help='包含 summary.json 的单条录像目录')
    parser.add_argument('--start', type=float, default=0., help='起点（秒），默认 0')
    parser.add_argument('--end', type=float, help='终点（秒），默认片尾')
    parser.add_argument('--fps', type=int, choices=range(1, 16), default=12)
    parser.add_argument('--review', action='store_true', help='在点云和关键回执处额外定格一秒，保留原时钟')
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
