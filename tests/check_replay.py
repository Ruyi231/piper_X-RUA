"""Isolated browser acceptance: python -m tests.check_replay [--images .tmp/views]."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

from playwright.sync_api import sync_playwright

from frontend.check_ui import launch_browser, isolated_page
from tests.live import service


def check_viewer(http, uid, out, *, folder=None):
    if folder:
        url = (Path(__file__).resolve().parents[1]/'frontend'/'replay.html').as_uri()
        history = json.loads((folder/'manifest.json').read_bytes())
        uid = history['id']
    else:
        url = str(http.base_url).rstrip('/')+'/replay.html?id='+uid
        history = http.get('/api/recordings/'+uid).raise_for_status().json()
    failures, requests = [], []
    with sync_playwright() as pw:
        browser = launch_browser(pw)
        try:
            page = browser.new_page() if folder else isolated_page(browser, http)
            if folder:
                page.context.set_offline(True)
            page.on('pageerror', lambda err: failures.append(str(err)))
            page.on('request', lambda req: requests.append((req.method, req.url)))
            page.set_default_timeout(8000)
            page.set_viewport_size(dict(width=1536, height=864))
            page.goto(url)
            if folder:
                assert page.is_visible('#browse') and page.is_disabled('#recording')
                with page.expect_file_chooser() as choose:
                    page.click('#browse')
                choose.value.set_files(folder.resolve())
            page.wait_for_selector('main:visible')
            assert page.input_value('#recording') == uid
            assert page.locator('#events button').count() == len(history['events']) == 8

            def jump(index):
                page.locator('#events button').nth(index).click()
                assert page.locator('#events button').nth(index).get_attribute('aria-current') == 'true'

            def settled():
                page.wait_for_function("""() => [...document.querySelectorAll('.picture canvas')].every(
                    c => !c.hidden && c.width === 640 && c.height === 480) &&
                    !document.querySelector('#ply').hidden""")
                page.evaluate('() => new Promise(r => requestAnimationFrame(() => requestAnimationFrame(() => r())))')

            def screenshot(name):
                if out:
                    out.mkdir(parents=True, exist_ok=True)
                    page.screenshot(path=out/(name+'.png'), full_page=True)

            jump(1)
            page.get_by_text('查看观测选点', exact=True).click()
            page.wait_for_function("document.querySelector('#photo span').textContent.includes('ROI')")
            screenshot('replay-roi')
            page.keyboard.press('Escape')
            page.wait_for_selector('#photo:not([open])', state='attached')
            if not folder:
                assert page.get_attribute('#ply', 'href').endswith('/points/0')
            with page.expect_download() as ply:
                page.click('#ply')
            lines = ply.value.path().read_text(encoding='ascii').splitlines()
            assert lines[0] == 'ply' and 'comment units mm' in lines
            vertices = lines[lines.index('end_header')+1:]
            assert len(vertices) == history['clouds'][0]['count']
            if folder:
                saved = json.loads((folder/'cloud-0.json').read_bytes())
                assert list(map(float, vertices[0].split())) == saved['points'][0]
            jump(0)
            links = '#detail a[href^="blob:"]' if folder else '#detail a[href*="/observations/0/"]'
            assert page.locator(links).count() == 2
            jump(5)
            settled()
            assert page.locator('#candidates button').count() == 3
            assert '2/3 通过' in page.inner_text('#events')
            assert page.locator('#candidates button').nth(1).inner_text().endswith('已提交')
            assert 'OBSTACLE_COLLISION' in page.inner_text('#detail')
            assert page.inner_text('#execution') == '未实动'
            assert '原色+高度色' in page.inner_text('#cloudInfo')
            if not folder:
                assert page.get_attribute('#ply', 'href').endswith('/points/4')
            screenshot('replay-plans')
            page.click('#fullPlot')
            settled()
            assert page.is_visible('.space.enlarged')
            screenshot('replay-space')
            page.click('#focus')
            assert page.get_attribute('#focus', 'aria-pressed') == 'false'
            page.click('#focus')
            page.keyboard.press('Escape')
            assert not page.is_visible('.space.enlarged')
            page.locator('#detail .evaluation').first.click()
            assert page.locator('#candidates [aria-pressed=false]').count() == 2
            page.locator('#detail .evaluation').first.click()
            assert not page.locator('#candidates [aria-pressed=false]').count()
            page.get_by_text('查看提交 #1', exact=True).click()
            assert page.inner_text('#execution') == '已实动' and '#1' in page.inner_text('#candidates')
            assert page.locator('#detail button.stageJump').count() >= 6
            page.click('#detail button.stageJump[data-step="3"]')
            assert '夹持' in page.inner_text('#stage')
            page.select_option('#speed', '2')
            page.click('#play')
            page.wait_for_selector('[data-field=pads] td.good')
            page.click('#play')
            assert page.get_attribute('#play', 'aria-label') == '播放'
            middle = next(s['t_ms'] for s in history['samples'] if s.get('stage') == 'move_pose' and s.get('step') == 5)
            page.locator('#seek').evaluate("""(el, ms) => {
                el.value = ms; el.dispatchEvent(new Event('input', {bubbles:true}));
            }""", middle+240)
            settled()
            assert '指定位姿' in page.inner_text('#stage')
            assert page.locator('[data-field=pads] td.good').count() == 1
            assert page.locator('#detail button.stageJump.active').get_attribute('data-step') == '5'
            screenshot('replay-motion')
            page.click('#chartToggle')
            assert not page.is_visible('.feedback table')
            chart = page.locator('.signalPlot canvas')
            assert chart.is_visible()
            first = chart.screenshot()
            page.select_option('#signals select', 'xyz_mm:2')
            assert chart.screenshot() != first
            page.select_option('#signals select', 'pad_normal_n:1')
            assert '—' not in page.inner_text('#signals .left')
            screenshot('replay-signals')
            signal = page.locator('#signalSeek')
            signal.press('Home')
            assert page.input_value('#seek') == '0'
            signal.press('End')
            assert int(page.input_value('#seek')) == history['duration_ms']
            signal.evaluate("""(el, ms) => {
                el.value = ms; el.dispatchEvent(new Event('input', {bubbles:true}));
            }""", middle+240)
            settled()
            assert int(page.input_value('#seek')) == middle+240
            assert page.locator('#detail button.stageJump.active').get_attribute('data-step') == '5'
            page.click('#chartToggle')
            assert page.is_visible('.feedback table')
            plot = page.locator('#plot')
            before = page.locator('.viewport').screenshot()
            plot.press('ArrowRight')
            page.click('#zoomIn')
            settled()
            assert page.locator('.viewport').screenshot() != before
            page.click('#resetView')
            page.click('button[data-layer=cloud]')
            assert not page.is_visible('#ply')
            page.click('button[data-layer=cloud]')
            settled()
            page.locator('button.picture').first.click()
            assert page.locator('figure.large').count() == 1
            page.keyboard.press('Escape')
            assert page.locator('figure:visible').count() == 4
            with page.expect_download(timeout=20000) as avi:
                page.locator('button.avi').first.click()
            assert avi.value.suggested_filename.endswith('-head_overview.avi')
            with avi.value.path().open('rb') as f:
                assert f.read(4) == b'RIFF'
            page.get_by_text('对照候选 #1', exact=True).click()
            assert page.locator('#candidates button').count() == 3
            for width, height in [(1920, 1080), (1366, 768), (1280, 720), (960, 720),
                                  (768, 864), (640, 720), (390, 844), (320, 680)]:
                page.set_viewport_size(dict(width=width, height=height))
                settled()
                overflow = page.evaluate("""() => {
                    const nodes = [document.documentElement, ...document.querySelectorAll(
                        '.card,.topbar,.transport,.heading,table,#layers,#candidates')];
                    return nodes.filter(e => e.scrollWidth > e.clientWidth+2 ||
                        (e.matches('.card') && e.scrollHeight > e.clientHeight+2))
                        .map(e=>[e.className || e.tagName, e.scrollWidth-e.clientWidth, e.scrollHeight-e.clientHeight]);
                }""")
                print('layout', width, height, overflow or 'PASS')
                if width in (1366, 390):
                    screenshot(f'replay-{width}')
                assert not overflow
                page.click('#chartToggle')
                assert chart.is_visible()
                assert page.locator('.feedback').evaluate(
                    '(el) => el.scrollWidth <= el.clientWidth + 2 && el.scrollHeight <= el.clientHeight + 2')
                page.click('#chartToggle')
            page.click('#next')
            assert page.inner_text('#execution') == '已实动'
            page.click('#prev')
            assert page.inner_text('#execution') == '未实动'
            if folder:
                check_archives(page, history)
            assert not failures, failures
            for method, address in requests:
                if folder:
                    assert address.startswith(('file:', 'data:', 'blob:')), address
                assert method == 'GET' and ('/api/' not in address or '/api/recordings' in address), address
            print(len(requests), 'GETs only; ROI, layers, candidates, feedback curves, synchronized scrub, AVI and PLY PASS')
        finally:
            browser.close()


def check_archives(page, history):
    """Read only sealed folders, isolate a corrupt index from other footage."""
    with TemporaryDirectory(prefix='replay-files-') as tmp:
        base = Path(tmp)
        for digit in '1234':
            target = base/('copy-'+digit)
            target.mkdir()
            summary = dict(id=digit*32, status='ready', started_at=history['started_at'],
                           duration_ms=history['duration_ms'])
            if digit != '3':  # missing publication barrier
                (target/'summary.json').write_text(json.dumps(summary), encoding='utf8')
            if digit == '4':  # interrupted index
                continue
            manifest = dict(summary, version=1, cameras={'head_overview': [0]})
            (target/'manifest.json').write_text(json.dumps(manifest), encoding='utf8')
            (target/'head_overview.avi').write_bytes(b'RIFF')
            (target/'head_overview.idx').write_bytes(bytes([255])*12)
        page.set_input_files('#folder', base)
        page.wait_for_function("document.querySelector('#recording').options.length === 2")
        page.select_option('#recording', '2'*32)
        page.get_by_text('帧索引越界', exact=True).wait_for()
        assert not page.locator('.picture canvas:visible').count()
        assert not page.locator('#events button').count()
        assert not page.is_visible('#ply')
        page.set_input_files('#folder', base/'copy-3')
        page.get_by_text('未找到已保存的录像', exact=True).wait_for()
        assert not page.is_visible('main') and page.is_disabled('#recording')


def run():
    parser = argparse.ArgumentParser()
    parser.add_argument('--images', type=Path)
    parser.add_argument('--fixture', type=Path, help='directory of a previously recorded run_example take')
    parser.add_argument('--offline', action='store_true', help='read --fixture via file:// without a server')
    args = parser.parse_args()
    if args.offline:
        if not args.fixture:
            parser.error('--offline needs a --fixture recording folder')
        return check_viewer(None, None, args.images, folder=args.fixture)
    with TemporaryDirectory(prefix='replay-ui-') as tmp:
        if args.fixture:
            # An isolated mock server can read an existing fixture without running any motions.
            assert args.fixture.parent.name == 'recordings' and (args.fixture/'summary.json').is_file()
            with service(args.fixture.parent.parent/'episodes', 'mock') as (client, _):
                check_viewer(client, args.fixture.name, args.images)
        else:
            from tests.test_replay import run_example
            with service(Path(tmp)/'episodes') as (client, _):
                uid, *_ = run_example(client)
                check_viewer(client, uid, args.images)


if __name__ == '__main__':
    run()
