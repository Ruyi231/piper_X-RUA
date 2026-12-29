"""Edge headless simulation acceptance. Only visible controls can move the arms."""
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter

import numpy as np
from playwright.sync_api import sync_playwright

from frontend.check_ui import layouts
from tests.manual_sequences import actions
from tests.live import service
from tests.test_tidy import pixels


def verify_arrows(page, state, arm):
    # Read the actual rendered SVG transforms after the POST handler has updated the panel.
    page.wait_for_selector('#move button:enabled')
    # The 350 ms poll can publish a newer servo sample between POST and inspection.
    # Read the displayed TCP and SVGs in one browser turn; keep the angular gate.
    tcp, arrows = page.locator('.triad:visible').evaluate_all("""svgs => [state[arm].xyz_mm, svgs.map(svg =>
        [...svg.querySelectorAll('path')].map(path => {
            const matrix = path.transform.baseVal.getItem(0).matrix;
            return [matrix.a, matrix.b];
        }))]""")
    np.testing.assert_allclose(tcp, state[arm]['xyz_mm'], atol=.1)
    assert len(arrows) == 2
    for name, actual in zip(('head_overview', 'table_side'), arrows):
        view = state['camera_views'][name]
        p = np.array(tcp) - view['origin_mm']
        basis = np.array([view['right'], view['down']])

        def project(x):
            return (basis @ x) / (x @ view['forward'])

        shifts = np.array([project(p + axis * 10) - project(p) for axis in np.eye(3)])
        expected = shifts / np.linalg.norm(shifts, axis=1, keepdims=True)
        np.testing.assert_allclose(actual, expected, atol=2e-6)


def execute(page, scene):
    started = perf_counter()
    arm = step = None
    for route, payload in actions(scene):
        if arm != payload['arm']:
            arm = payload['arm']
            page.locator(f'[data-arm="{arm}"]').click()
        if route == '/api/step':
            delta = payload['delta']
            if abs(delta) != step:
                step = abs(delta)
                page.locator(f'[data-step="{step}"]').click()
            label = ('+' if delta > 0 else '-') + payload['axis'].upper()
            target = page.locator('#move button').filter(has_text=label)
        else:
            target = page.locator(f'[data-grip="{payload["action"]}"]')
        with page.expect_response('**' + route) as reply:
            target.click()
        assert reply.value.request.post_data_json == payload
        result = reply.value.json()
        assert result['ok'], result
        verify_arrows(page, result['state'], arm)
    message = '巧克力礼盒已入盒' if scene == 'gso_bimanual_handover' else '积木已入盒'
    page.get_by_text(message, exact=True).wait_for()
    elapsed = perf_counter() - started
    print(scene, 'mouse-only automation:', round(elapsed, 2), 'seconds', flush=True)
    assert elapsed < 120
    assert result['state']['task_success'] and result['state']['scene'] == scene


def check_retraction(page):
    # Approach J4 with presets, intentionally exceed reach, then reverse without reset.
    def click(delta):
        page.locator(f'[data-step="{abs(delta)}"]').click()
        label = '+Z' if delta > 0 else '-Z'
        with page.expect_response('**/api/step') as reply:
            page.locator('#move button').filter(has_text=label).click()
        result = reply.value.json()
        page.wait_for_selector('#move button:enabled')
        return result

    for delta in (80, 80, 40, 10, 10):
        high = click(delta)
        assert high['ok'], high
    failed = click(80)
    assert failed['code'] == 'JOINT_LIMIT' and failed['pos_err_mm'] > 3
    # A rejected target does not cancel residual settling of the previous one.
    for field in ('xyz_mm', 'rpy_deg', 'jaw_mm'):
        np.testing.assert_allclose(failed['state']['left'][field], high['state']['left'][field], atol=.1)
    assert 'left_joint4' in page.locator('#result').inner_text()
    z = high['state']['left']['xyz_mm'][2]
    for i in range(50):
        delta = (-80, 80, -40, 40)[i % 4]
        result = click(delta)
        z += delta
        assert result['ok'] and abs(result['state']['left']['xyz_mm'][2]-z) < 1, (i, result)
    with page.expect_response('**/api/reset') as reset:
        page.locator('#reset').click()
    assert reset.value.json()['ok']
    print('J4 reversal without reset + 50 real button clicks PASS', flush=True)


def run():
    with TemporaryDirectory() as tmp:
        with service(Path(tmp)) as (client, _), sync_playwright() as pw:
            check_browser(client, pw)
        record, = Path(tmp).glob('*.json')
        episode = json.loads(record.read_text(encoding='utf8'))
        assert episode['automatic'] and episode['summary']['success']
        assert episode['summary']['total_steps'] == 5 + 1 + 50 + 1 + 12 + 1 + 35 + 2 + 29 + 4 + 4 + 5
        assert episode['summary']['rejected'] == 4


def check_browser(client, pw):
    browser = pw.chromium.launch(channel='msedge', headless=True,
                                 args=['--disable-background-networking', '--disable-crash-reporter'])
    try:
        page = browser.new_page()
        page.set_default_timeout(15000)
        errors = []
        page.on('pageerror', lambda exc: errors.append(str(exc)))
        page.goto(str(client.base_url), wait_until='domcontentloaded')
        page.wait_for_function("document.querySelectorAll('figure.live').length===4 && +document.querySelector('#fps').innerText > 0")
        layouts(page)
        page.set_viewport_size({'width': 1536, 'height': 864})
        page.wait_for_timeout(1000)
        page.screenshot(path=Path(__file__).resolve().parents[1] / '.tmp' / 'piperx-panel.png')
        # External trajectory: only the human dashboard can stop and reset it.
        with ThreadPoolExecutor(max_workers=1) as pool:
            pending = pool.submit(client.post, '/api/move_arc', json={
                'arm': 'left', 'target_xyz_mm': [40, 0, 100], 'duration_s': 4})
            page.wait_for_function("/轨迹执行中.*Left arm.*[1-9].*%/.test(document.querySelector('#result').innerText)")
            assert page.is_disabled('#move button:first-child') and page.is_enabled('#estop')
            page.keyboard.press('Escape')
            assert pending.result(timeout=2).json()['code'] == 'ESTOP_ACTIVE'
            page.wait_for_selector('body.stopped #estop:enabled')
            page.locator('#estop').click()
            page.wait_for_selector('body:not(.stopped) #reset:enabled')
            page.locator('#reset').click()
            page.wait_for_selector('body:not(.stopped) #move button:enabled')
            print('Live trajectory progress and ESC interrupt PASS', flush=True)
            pending = pool.submit(client.post, '/api/execute_sequence', json={
                'arm': 'left', 'actions': [{'type': 'move_arc', 'target_xyz_mm': [0, -100, 100]},
                                           {'type': 'gripper', 'action': 'close'}]})
            page.wait_for_function("document.querySelector('#result').innerText.includes('左臂 · 弧线移动 1/2')")
            assert page.is_disabled('#move button:first-child') and page.is_enabled('#estop')
            page.keyboard.press('Escape')
            result = pending.result(timeout=2).json()
            assert result['code'] == 'ESTOP_ACTIVE' and len(result['steps']) == 1
            page.wait_for_selector('body.stopped #estop:enabled')
            page.locator('#estop').click()
            page.wait_for_selector('body:not(.stopped) #reset:enabled')
            page.locator('#reset').click()
            page.wait_for_selector('body:not(.stopped) #move button:enabled')
            print('Live skill progress and ESC interrupt PASS', flush=True)
            frame = client.get('/api/observe').raise_for_status().json()
            target, dest = pixels(frame, 'cube')
            pending = pool.submit(client.post, '/api/tidy_item', json={
                'frame_id': frame['frame_id'], 'target_uv': target, 'destination_uv': dest})
            page.wait_for_function("document.querySelector('#result').innerText.includes('左臂 · 同步调爪与接近 1/7')")
            assert page.is_disabled('#move button:first-child') and page.is_enabled('#estop')
            page.keyboard.press('Escape')
            result = pending.result(timeout=2).json()
            assert result['code'] == 'ESTOP_ACTIVE' and result['verification'] is None
            assert [s['stage'] for s in result['steps']] == ['approach']
            page.wait_for_selector('body.stopped #estop:enabled')
            page.locator('#estop').click()
            page.wait_for_selector('body:not(.stopped) #reset:enabled')
            page.locator('#reset').click()
            page.wait_for_selector('body:not(.stopped) #move button:enabled')
            print('Tidy approach progress and ESC interrupt PASS', flush=True)
        check_retraction(page)
        execute(page, 'single_pick_place')
        page.set_viewport_size({'width': 960, 'height': 1080})
        page.locator('#switch').click()
        page.get_by_text('双臂交接', exact=True).wait_for()
        execute(page, 'bimanual_handover')
        page.locator('#switch').click()
        page.get_by_text('家居分拣', exact=True).wait_for()
        page.get_by_text('黄色可可粉罐、蓝绿马克杯、橙色机器人', exact=True).wait_for()
        page.wait_for_function("+document.querySelector('#fps').innerText >= 10")
        layouts(page)
        page.set_viewport_size({'width': 1536, 'height': 864})
        page.locator('#switch').click()
        page.get_by_text('实物交接', exact=True).wait_for()
        execute(page, 'gso_bimanual_handover')
        assert not errors, errors
        page.goto('about:blank')
        page.wait_for_timeout(300)
    finally:
        browser.close()


if __name__ == '__main__':
    run()
