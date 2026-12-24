r"""Run from the project root: .\.venv\Scripts\python.exe -m frontend.check_ui"""
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

from playwright.sync_api import sync_playwright

from tests.live import service


SIZES = [(1920, 1080), (1536, 864), (1280, 720), (960, 1080), (768, 864), (640, 720)]


def layouts(page):
    for width, height in SIZES + [(1366, 768), (1024, 720), (1152, 720), (960, 720), (720, 864),
                                  (1280, 610), (1366, 650), (1024, 640)]:
        page.set_viewport_size({'width': width, 'height': height})
        errors = page.evaluate('''() => {
            const errors = [];
            const box = e => e.getBoundingClientRect();
            const all = s => [...document.querySelectorAll(s)];
            for (const el of all('body, main, aside, header, footer, button, figcaption, .reading, #result, .line, .slider, .block')) {
                if (el.scrollWidth > el.clientWidth + 1 || el.scrollHeight > el.clientHeight + 1)
                    errors.push([el.id || el.className || el.tagName, el.scrollWidth - el.clientWidth, el.scrollHeight - el.clientHeight]);
            }
            for (const el of all('button, input')) {
                const r = box(el);
                if (el.tagName === 'BUTTON' && (r.height < 36 || !el.innerText.trim())) errors.push(el.innerText + ' size');
                if (!el.contains(document.elementFromPoint(r.x+r.width/2,r.y+r.height/2))) errors.push(el.innerText + ' covered');
            }
            for (const el of all('img')) {
                const r = box(el);
                if (getComputedStyle(el).objectFit !== 'contain' || el.naturalWidth !== 640 || el.naturalHeight !== 480 || Math.min(r.height,r.width*.75) < 100) errors.push(['image', r.width,r.height]);
            }
            return errors;
        }''')
        print(width, height, errors or 'PASS', flush=True)
        assert not errors, (width, height, errors)
        if '--preview' in sys.argv and (width, height) in SIZES:
            page.screenshot(path=f'frontend/preview{width}.png')


def run():
    with TemporaryDirectory(prefix='panel-') as tmp, service(Path(tmp) / 'episodes', 'mock') as (client, _), sync_playwright() as pw:
        print(client.base_url, flush=True)
        browser = pw.chromium.launch(channel='msedge', headless=True, args=['--disable-background-networking', '--disable-crash-reporter'])
        try:
            page = browser.new_page()
            page.set_default_timeout(7000)
            failures = []
            page.on('pageerror', lambda error: failures.append(str(error)))
            page.on('console', lambda msg: failures.append(msg.text) if msg.type == 'error' else None)
            page.goto(str(client.base_url), wait_until='domcontentloaded')
            page.wait_for_function("document.querySelectorAll('figure.live').length===4 && +document.querySelector('#fps').innerText > 0")
            layouts(page)
            interactions(page, client)
            assert not failures, failures
        finally:
            browser.close()


def interactions(page, client):
    page.set_viewport_size({'width': 1280, 'height': 720})
    page.evaluate('''() => {
        window.clicked = new Set();
        document.addEventListener('click', event => {
            const target = event.target.closest('button');
            if (target) window.clicked.add(target);
        });
    }''')
    read = page.inner_text
    click = page.click

    def send(selector, path, payload, expected='OK', position=None):
        with page.expect_response('**/api/' + path) as response:
            if selector == 'Escape':
                page.keyboard.press('Escape')
            else:
                click(selector, position=position)
        result = response.value.json()
        assert response.value.request.post_data_json == payload, response.value.request.post_data_json
        assert result['code'] == expected, result
        page.wait_for_function("!document.querySelector('.pending')")
        return result['state']

    # The mock burns a changing timestamp into each JPEG. Compare decoded pixels, not just requests.
    def frames():
        return page.evaluate('''() => Array.from(document.images, img => {
            const canvas = document.createElement('canvas');
            canvas.width = 640; canvas.height = 60;
            canvas.getContext('2d').drawImage(img, 0, 0);
            return canvas.toDataURL();
        })''')

    first = frames()
    page.wait_for_timeout(350)
    assert len(first) == 4 and all(x != y for x, y in zip(first, frames()))
    assert page.locator('.triad:visible').count() == 2
    for n in [0, 2]:
        click('#overlay')
        assert page.locator('.triad:visible').count() == n
    print('4 changing MJPEG streams, axes on/off PASS', flush=True)

    for mode in ['skydive', 'manual']:
        result = send(f'[data-mode={mode}]', 'mode', {'control_mode': mode})
        assert result['control_mode'] == mode
        assert page.get_attribute(f'[data-mode={mode}]', 'aria-pressed') == 'true'
    assert read('#stepValue') == '40 mm'
    for key, value in [('Home', 1), ('End', 100)]:
        page.press('#step', key)
        assert read('#stepValue') == f'{value} mm' and read('#limit') == str(value)
    for key, values in [('step', [10, 80, 40]), ('angle', [1, 15, 5])]:
        for value in values:
            selector = f'[data-{key}="{value}"]'
            click(selector)
            assert page.get_attribute(selector, 'aria-pressed') == 'true'
            if key == 'step':
                assert read('#stepValue') == f'{value} mm' and read('#limit') == str(value)
    print('Modes, translation 1..100, presets and angles PASS', flush=True)

    for side in ['right', 'left']:
        click(f'[data-arm={side}]')
        assert page.get_attribute(f'[data-arm={side}]', 'aria-pressed') == 'true'
        start = client.get('/api/state').json()[side]
        for group, mode, step, field in [('move', 'translate', 40, 'xyz_mm'), ('rotate', 'rotate', 5, 'rpy_deg')]:
            for i in range(6):
                axis, delta = 'xyz'[i % 3], step * (-1 if i < 3 else 1)
                result = send(f'#{group} button:nth-child({i+1})', 'step',
                              {'arm': side, 'mode': mode, 'axis': axis, 'delta': delta})
                start[field][i % 3] += delta
                assert result[side][field] == start[field]
                assert read(f'.{side} .{axis} b') == f"{start['xyz_mm'][i % 3]:.1f}"
                assert page.get_attribute('#result', 'data-tone') == 'ok'
        for action, value in [('close', 0), ('open', 100)]:
            result = send(f'[data-grip={action}]', 'gripper', {'arm': side, 'action': action})
            assert result[side]['jaw_mm'] == value and read('#jawValue') == f'{value} mm'
        box = page.locator('#jaw').bounding_box()
        result = send('#jaw', 'gripper', {'arm': side, 'action': 'set', 'opening_mm': 50},
                      position={'x': box['width']/2, 'y': box['height']/2})
        assert result[side]['jaw_mm'] == 50 and read(f'.{side} .opening b') == '50.0'
        print(side, '12 motions, 3 jaw actions, telemetry PASS', flush=True)

    page.set_viewport_size({'width': 640, 'height': 720})
    for scene, title, names in [
        ('bimanual_handover', '双臂交接', '橙色积木'),
        ('gso_semantic_sorting', '家居分拣', '黄色可可粉罐、蓝绿马克杯、橙色机器人'),
        ('gso_bimanual_handover', '实物交接', '巧克力礼盒'),
        ('single_pick_place', '单臂抓放', '橙色积木'),
    ]:
        result = send('#switch', 'reset', {'scene': scene})
        assert result['scene'] == scene and read('#scene') == title
        assert read('#objects') == names
    click('[data-step="80"]')
    down = '#move button:nth-child(3)'
    for expected in ['OK', 'OK', 'LIMIT_CLAMPED']:
        result = send(down, 'step', {'arm': 'left', 'mode': 'translate', 'axis': 'z', 'delta': -80}, expected)
    assert result['left']['xyz_mm'][2] == 11 and 'LIMIT_CLAMPED' in read('#result')
    assert page.get_attribute('#result', 'data-tone') == 'warning'
    send(down, 'step', {'arm': 'left', 'mode': 'translate', 'axis': 'z', 'delta': -80}, 'TABLE_COLLISION')
    assert 'TABLE_COLLISION' in read('#result') and '左臂 Z=-69mm' in read('#result')
    assert page.get_attribute('#result', 'data-tone') == 'error'
    send('#reset', 'reset', {})
    assert read('.left .z b') == '200.0'
    print('Scene switch, limit rejection, reset PASS', flush=True)

    def unlock():
        page.wait_for_selector('body.stopped #estop:enabled')
        assert page.is_disabled(down) and page.is_disabled('#jaw')
        assert read('#estop span') == '解除急停'
        result = send('#estop', 'estop', {'active': False})
        assert not result['estop'] and page.is_enabled(down)

    send('#estop', 'estop', {'active': True})
    send('Escape', 'estop', {'active': True})
    unlock()
    posts = []
    page.on('request', lambda req: posts.append(req.post_data_json) if req.url.endswith('/api/step') else None)
    with page.expect_response('**/api/step') as step_reply:
        click(down)
        assert page.is_disabled(down) and '执行中' in read('#result')
        page.evaluate("document.querySelector('#move button').click()")
        send('Escape', 'estop', {'active': True})
    assert step_reply.value.json()['code'] == 'ESTOP_ACTIVE' and len(posts) == 1
    unlock()
    assert send('#reset', 'reset', {})['left']['xyz_mm'][2] == 200
    print('Busy guard, button/ESC latch, ESC interrupt, explicit unlock PASS', flush=True)

    # A second controller issues a command. Only the state poll can update this page.
    client.post('/api/gripper', json={'arm': 'right', 'action': 'set', 'opening_mm': 36}).raise_for_status()
    page.wait_for_function("document.querySelector('.right .opening b').innerText === '36.0'")
    missing = page.evaluate('''() => Array.from(document.querySelectorAll('button'))
        .filter(b => !window.clicked.has(b)).map(b => b.innerText)''')
    assert not missing, missing
    assert page.locator('button').count() == 28
    print('External telemetry and', page.locator('button').count(), 'buttons PASS', flush=True)


if __name__ == '__main__':
    run()
