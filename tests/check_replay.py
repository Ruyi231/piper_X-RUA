"""Isolated browser acceptance: python -m tests.check_replay [--images .tmp/views]."""
import argparse
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory

from playwright.sync_api import sync_playwright

from frontend.check_ui import launch_browser, isolated_page
from tests.check_story import check_story
from tests.live import service


def readonly(requests, failures, folder):
    assert not failures, failures
    for method, address in requests:
        if folder:
            assert address.startswith(('file:', 'data:', 'blob:')), address
        assert method == 'GET' and ('/api/' not in address or '/api/recordings' in address), address


def check_inspection(page, event, index, screenshot):
    """A successful round trip can still have insufficient visual evidence."""
    page.locator('#events button').nth(index).click()
    page.wait_for_selector('#optics[aria-pressed=true]')
    scan = event['inspection']
    pair = [row for row in scan['views'] if row['camera'].endswith('_wrist')]
    assert page.locator('.viewStats button').count() == 4
    assert abs(page.evaluate('inspection.span')-scan['baseline_mm']) < .03
    if event.get('geometry', {}).get('scope') == 'visible_patch':
        assert '实例未确认' in page.inner_text('#detail')
    if 'view_yaw_deg' in scan:
        assert f"请求方位 {scan['view_yaw_deg']:.1f}°" in page.inner_text('#detail')
    if 'view_yaws_deg' in scan:
        request = scan['view_yaws_deg']
        fx, fy, _ = scan['focus_mm']
        measured = [math.degrees(math.atan2(fy-y, fx-x))
                    for x, y, _ in (v['origin_mm'] for v in pair)]
        assert page.evaluate('inspection.requested') == request
        assert all(abs(x-y) < 1e-6 for x, y in zip(measured, page.evaluate('inspection.observed'), strict=True))
        text = page.inner_text('#detail')
        for title, (a, b) in [('请求', request), ('实测', measured)]:
            assert f'{title} W1 {a:.1f}° → W2 {b:.1f}°' in text
        assert '计划焦点' in text
    else:
        assert not page.evaluate('inspection.requested || inspection.observed')
    rays = scan.get('confirmed_rays_mm', [])
    assert page.evaluate('inspection.confirmed') == rays
    if rays:
        assert f'复核 {len(rays)} 个原像素' in page.inner_text('#detail')
    assert page.evaluate('inspection.wrists.map(v=>v.origin)') == [r['origin_mm'] for r in pair]
    tagged = page.evaluate('Boolean(inspection.wrists[0].frame.inspection_view)')
    assert page.evaluate('inspection.wrists.map(v=>v.frustum?.length||0)') == ([4,4] if tagged else [0,0])
    assert page.evaluate("""() => {
        const event = take.events[selected], rows = take.clouds;
        const [a,b] = inspection.wrists.map(v => v.frame);
        const data = {...a,points: Array(a.count).fill([1,2,3])};
        if (!matchesCloud(a,data) || matchesCloud(b,data) || matchesCloud(a,{...data,t_ms:a.t_ms+1})) return false;
        if (a.inspection_view && matchesCloud(a,{...data,inspection_view:b.inspection_view})) return false;
        const missing = inspectionReport(event, rows.filter(f => f !== a));
        if (missing.wrists[0].frame || (!!missing.wrists[1].frame !== !!b.inspection_view) ||
            missing.observed || missing.confirmed.length) return false;
        const fake = structuredClone(event);
        delete fake.inspection.view_yaws_deg;
        delete fake.request?.view_yaws_deg;
        delete fake.request?.view_yaw_deg;
        fake.inspection.view_yaw_deg = 0;
        fake.inspection.views[2].origin_mm = null;
        fake.inspection.views[3].points = 0;
        fake.geometry = null;
        const partial = inspectionReport(fake, rows);
        if (partial.span !== null || partial.anchor !== null || partial.wrists[0].origin) return false;
        const note = inspectionDetail(partial,()=>{}).textContent;
        if (!note.includes('0.0°') || !note.includes('/ 0')) return false;
        const single = structuredClone(event);
        single.inspection.views = single.inspection.views.slice(0,3);
        const one = inspectionReport(single, rows.filter(f => f !== b));
        if (one.span !== null || one.wrists.length !== 1 || one.wrists[0].frame !== a) return false;
        single.inspection.views[2].origin_mm.push(1);
        single.geometry.anchor_mm.push(1);
        const malformed = inspectionReport(single, rows);
        if (malformed.wrists.some(v => v.origin || v.frustum) || malformed.anchor) return false;
        if (b.inspection_view) {
            const duplicate = inspectionReport(event, [...rows,b]);
            if (duplicate.wrists[1].frame) return false;
            for (const alter of [t => { t[0] = t[1].slice(); },
                               t => { t[2] = t[2].map(v => -v); },
                               t => { t[3][3] = 0; }]) {
                const meta = structuredClone(b.inspection_view);
                alter(meta.T_world_cam);
                if (opticalFrame(meta, inspection.wrists[1].origin)) return false;
            }
            const moved = structuredClone(b);
            moved.inspection_view.T_world_cam[1][3] += .01;
            const stale = inspectionReport(event, rows.map(f => f === b ? moved : f));
            if (stale.wrists[1].frame || stale.wrists[1].frustum || stale.observed ||
                stale.confirmed.length) return false;
            if (inspection.requested) {
                const mirror = structuredClone(event);
                mirror.inspection.view_yaws_deg.reverse();
                const bad = inspectionReport(mirror,rows);
                if (bad.yaw != null || bad.requested) return false;
                mirror.request.view_yaws_deg.reverse();
                const reversed = inspectionReport(mirror,rows);
                if (reversed.requested[0] !== inspection.requested[1] ||
                    reversed.observed[0] !== inspection.observed[0]) return false;
                mirror.request.view_yaw_deg = 0;
                const mixed = inspectionReport(mirror,rows);
                if (mixed.yaw != null || mixed.requested) return false;
                for (const focus of [null, [0,0], [0,0,0,0], inspection.wrists[0].origin]) {
                    const missing = structuredClone(event);
                    missing.inspection.focus_mm = focus;
                    if (inspectionReport(missing,rows).observed) return false;
                }
            }
            if (inspection.confirmed.length) {
                for (const alter of [e => { e.ok = false; }, e => { e.geometry = null; },
                       e => { e.geometry.low_evidence = true; },
                       e => { e.inspection.confirmed_rays_mm = [[1, 2, null]]; },
                       e => { e.inspection.confirmed_rays_mm = Array(17).fill([0,1,2]); }]) {
                    const copy = structuredClone(event);
                    alter(copy);
                    if (inspectionReport(copy,rows).confirmed.length) return false;
                }
                if (inspectionReport(event,rows.filter(r=>r!==inspection.fusion)).confirmed.length) return false;
            }
        }
        return true;
    }""")
    buttons = page.locator('#viewpoints [data-cloud]')
    assert buttons.count() == 3
    def settled():
        page.wait_for_function("""() => !pendingDraw && cloudSlot.ready() && cameras.every(c=>c.frame.ready())""")
    page.click('#layers [data-layer=cloud]')
    for i, name in enumerate(['W1', 'W2', '融合']):
        button = buttons.nth(i)
        assert button.inner_text() == name
        button.click()
        settled()
        pos = int(button.get_attribute('data-cloud'))
        assert page.evaluate('shownCloud') == pos
        assert int(page.input_value('#seek')) == page.evaluate('take.clouds.find(c=>c.index===shownCloud).t_ms')
        assert page.locator('#viewpoints .active').inner_text() == name
        if rays:
            # Only resolved fusion may show rechecked pixels. Count coloured
            # strokes, not just the report: W1/W2 are prior measurements.
            assert page.evaluate("""() => {
                const {width,height} = ink.canvas;
                const data = ink.getImageData(0,0,width,height).data;
                return data.some((r,i)=> i%4===0 && r===143 && data[i+1]===42 && data[i+2]===170);
            }""") == (i == 2)
        if i < 2:
            assert name in page.locator('.viewStats .active').inner_text()
        if i == 1:
            screenshot('inspection-W2')
    before = page.locator('#plot').screenshot()
    page.click('#optics')
    settled()
    assert page.get_attribute('#optics', 'aria-pressed') == 'false'
    assert page.locator('#plot').screenshot() != before
    if rays:
        buttons.first.click()
        page.locator('.rayNote').click()
    else:
        page.click('#optics')
    settled()
    assert page.get_attribute('#optics', 'aria-pressed') == 'true'
    assert page.locator('#viewpoints .active').inner_text() == '融合'
    screenshot('inspection-merged')
    for width, height in [(1920,1080), (1366,768), (1280,720), (960,720),
                          (768,864), (640,720), (390,844), (320,680)]:
        page.set_viewport_size(dict(width=width, height=height))
        settled()
        assert page.locator('html,.card,#viewpoints,.viewStats').evaluate_all(
            'els => els.every(e=>e.scrollWidth<=e.clientWidth+2)'), (width,height)
        assert page.locator('#plot').bounding_box()['height'] > 120
        if width in (1920,1366,390):
            if width == 1920:
                screenshot('inspection-fusion-1920')
                buttons.nth(1).click()
                settled()
            screenshot(f'inspection-{width}')
    page.locator('#events button').nth(index+1).click()
    assert not page.locator('#optics,.viewStats').count()
    assert page.is_visible('#viewpoints') == page.is_visible('#pickupSelect')
    print('inspection views, measured baseline, synchronization, gaps, toggles and 8 sizes PASS; calibrated:', tagged)


def check_load(page, history, screenshot):
    def settle():
        page.wait_for_function('() => !pendingDraw && cloudSlot.ready() && cameras.every(c=>c.frame.ready())')

    rows = [(i, e) for i, e in enumerate(history['events']) if e.get('load_check')]
    assert rows
    page.set_viewport_size(dict(width=1536, height=864))
    for i, event in rows:
        sample = event['load_check']
        page.locator('#events button').nth(i).click()
        settle()
        assert sample['matched'] and sample['wrist']
        assert '原地持物腕' in page.inner_text('.loadSummary')
        assert '表面配准通过' in page.inner_text('.loadSummary')
        assert page.locator('#viewpoints .active').inner_text() == '复核'
        assert page.evaluate('shownCloud') == sample['cloud']
        assert int(page.input_value('#seek')) == sample['t_ms']
        assert page.is_visible('.loadLegend') and not page.is_disabled('#loadFit')
        assert page.evaluate("""() => {
            const event = take.events[selected];
            const detached = structuredClone(event);
            detached.load_check.t_ms++;
            if (loadReport(detached,take.clouds)?.frame) return false;
            const fake = structuredClone(event);
            fake.load_check.matched = false;
            if (loadReport(fake,take.clouds)) return false;
            const absent = structuredClone(event);
            const info = absent.load_check;
            info.matched = false;
            info.static_points = 15;
            info.shown_matched = info.matched_points = 0;
            info.wrist = false;
            delete info.cloud;
            const report = loadReport(absent,take.clouds);
            const note = loadDetail(report).textContent;
            return !report.frame && note.includes('未确认表面') &&
                note.includes('无对应点云') && !note.includes('持物腕');
        }""")
        before = page.locator('#plot').screenshot()
        page.click('#loadFit')
        settle()
        assert page.get_attribute('#loadFit', 'aria-pressed') == 'true'
        assert page.locator('#plot').screenshot() != before
        if event['action'] == 'execute_program':
            screenshot('load-registered')
        visible = page.locator('#plot').screenshot()
        page.click('.loadLegend .matched')
        settle()
        assert page.get_attribute('.loadLegend .matched', 'aria-pressed') == 'false'
        assert page.locator('#plot').screenshot() != visible
        page.click('.loadLegend .matched')
        settle()
        assert page.locator('#plot').screenshot() == visible
        assert page.is_disabled('.loadLegend .staticPoint') == (sample['static_points'] == 0)
        page.locator('#viewpoints button').first.click()
        settle()
        assert page.locator('#viewpoints .active').inner_text() == '场景'
        assert int(page.input_value('#seek')) == sample['t_ms']
        assert page.evaluate('shownCloud') != sample['cloud']
        assert not page.is_visible('.loadLegend') and page.is_disabled('#loadFit')
        assert page.get_attribute('#loadFit', 'aria-pressed') == 'false'
        page.locator('#viewpoints button').nth(1).click()
        settle()
        assert page.evaluate('shownCloud') == sample['cloud']
        assert page.is_visible('.loadLegend') and not page.is_disabled('#loadFit')
    for width, height in [(1920,1080), (1366,768), (1280,720), (960,720),
                          (768,864), (640,720), (390,844), (320,680)]:
        page.set_viewport_size(dict(width=width, height=height))
        settle()
        assert page.locator('html,.card,#viewpoints,.loadSummary,.loadLegend').evaluate_all(
            'els => els.every(e=>e.scrollWidth<=e.clientWidth+2)'), (width,height)
        assert page.locator('#plot').bounding_box()['height'] > 120
        if width in (1920,390):
            screenshot(f'load-{width}')
    page.locator('#events button').first.click()
    assert not page.locator('#loadFit').count() and not page.locator('.loadSummary').count()
    print('passive registration, same-time raw toggle, local zoom, incomplete checks and 8 sizes PASS')


def check_pickups(page, history, screenshot):
    def settle():
        page.wait_for_function('() => !pendingDraw && cloudSlot.ready() && cameras.every(c=>c.frame.ready())')

    rows = [(i,e) for i,e in enumerate(history['events']) if e.get('pickup_checks')]
    assert rows
    for i, event in rows:
        checks = event['pickup_checks']
        page.locator('#events button').nth(i).click()
        settle()
        assert page.is_visible('#pickupSelect') and '初抓' in page.inner_text('.loadSummary')
        assert page.evaluate('pickupChecks.length') == len(checks)
        if event['action'] == 'compare_programs':
            # Frame order is not a ranking. At a normal playback tick, an
            # unpinned scrub and the comparison receipt, show the raw scene.
            raw = page.evaluate('loadCheck.raw.index')
            assert page.evaluate('shownCloud') == raw
            for jump in (False, True):
                page.evaluate('([ms,jump]) => renderTime(ms,jump)', [checks[0]['t_ms'], jump])
                settle()
                assert page.evaluate('shownCloud') == raw
                assert not page.is_visible('#pickupHint')
            receipts = page.evaluate('take.moments.filter(m=>m.eventIndex===selected && m.kind==="response")')
            for receipt in receipts:
                idx = receipt['cloudIndex']
                assert idx is None or history['clouds'][idx]['color'] != 'pickup'
        for check in checks:
            key = str(check['cloud'])
            page.select_option('#pickupSelect', key)
            settle()
            assert page.input_value('#pickupSelect') == key
            assert page.evaluate('shownCloud') == check['cloud']
            assert int(page.input_value('#seek')) == check['t_ms']
            assert page.evaluate('loadCheck.s.candidates') == check['candidates']
            assert page.evaluate('loadCheck.s.stage') == check['stage']
            assert page.is_visible('.loadLegend') and not page.is_disabled('#loadFit')
            assert page.is_disabled('.loadLegend .matched') != check['matched']
            assert '不代表' in page.inner_text('.loadSummary')
            assert page.is_visible('#pickupHint')
            page.click('#layers button[data-layer=preview]')
            settle()
            assert not page.is_visible('#pickupHint')
            page.click('#layers button[data-layer=preview]')
            settle()
            assert page.is_visible('#pickupHint')
            page.click('#loadFit')
            settle()
            assert page.evaluate('localFit')
            if check['shown_matched']:
                page.click('.loadLegend .matched')
                settle()
                assert page.evaluate('!loadCheck.show[0] && loadCheck.show[1]')
                page.click('.loadLegend .matched')
            if event['action'] == 'compare_programs':
                screenshot(f'pickup-mask-{i}-{key}')
            raw = page.evaluate('loadCheck.raw.index')
            page.select_option('#pickupSelect', str(raw))
            settle()
            assert page.evaluate('shownCloud') == raw and not page.is_visible('.loadLegend')
            assert page.is_disabled('#loadFit') and not page.evaluate('localFit')
            assert not page.is_visible('#pickupHint') and '预检夹姿 ·' not in page.inner_text('.loadSummary')
        assert page.evaluate("""() => {
            const event = take.events[selected], rows = take.clouds;
            for (const change of [s=>s.t_ms++,s=>s.stage++,s=>s.matched_points++,
                      s=>s.arm='other', s=>s.tcp_mm[1]+=5, s=>s.candidates.push(s.candidates[0])]) {
                const fake = structuredClone(event);
                change(fake.pickup_checks[0]);
                if (pickupReports(fake,rows).length) return false;
            }
            const altered = structuredClone(rows);
            const mask = altered.find(c=>c.index===event.pickup_checks[0].cloud);
            mask.pickup_view.candidate++;
            if (pickupReports(event,altered).length) return false;
            const mixed = structuredClone(event);
            if (mixed.pickup_checks.length > 1) {
                const [a,b] = mixed.pickup_checks;
                [a.cloud,b.cloud] = [b.cloud,a.cloud];
                if (pickupReports(mixed,rows).length) return false;
            }
            return !pickupReports({...event, preflight:'physics'},rows).length;
        }""")
    page.locator('#events button').nth(rows[0][0]).click()
    page.select_option('#pickupSelect', str(rows[0][1]['pickup_checks'][0]['cloud']))
    settle()
    for width, height in [(1920,1080), (1366,768), (1280,720), (960,720),
                          (768,864), (640,720), (390,844), (320,680)]:
        page.set_viewport_size(dict(width=width, height=height))
        settle()
        assert page.locator('html,.card,#viewpoints,.loadSummary,.loadLegend').evaluate_all(
            'els => els.every(e=>e.scrollWidth<=e.clientWidth+2)'), (width,height)
        assert page.locator('#plot').bounding_box()['height'] > 120
        if width in (1920,390):
            screenshot(f'pickup-{width}')
    page.set_viewport_size(dict(width=1536,height=864))
    page.locator('#events button').first.click()
    assert not page.locator('#pickupSelect').count()
    print(len(rows),'initial assignments: shared and distinct candidates, actual timing, layers, 8 sizes PASS')


def check_keyframes(page, history):
    """Do not skip a five-ms response or two clouds sharing one tick."""
    assert page.locator('#moments').is_enabled()
    assert page.evaluate("""() => {
        const e = {number:10, t_ms:5, end_ms:6, action:'pixel_to_3d',ok:true};
        const img = {event:10,index:44,count:2,t_ms:6,source:'a'};
        const sample = (events,clouds) => reviewMoments({duration_ms:20,events,clouds});
        if (sample([e,e],[img]).length) return false;
        const extra = {...img,event:12};
        const shots = sample([e, {...e,number:12,t_ms:6,end_ms:20,ok:false,code:'REJECTED'}],
            [{...img,t_ms:0},{...img,t_ms:7},img,{...extra,index:19}, {...extra,index:3}]);
        return shots.length === 4 && shots[3].title.includes('REJECTED') &&
          shots.map(m=>m.t_ms).join() === '6,6,6,20' &&
          shots.map(m=>m.eventIndex).join() === '0,1,1,1' &&
          shots.slice(0,3).map(m=>m.cloudIndex).join() === '2,3,4' &&
          sample([{...e,code:'IN_PROGRESS'}],[]).length === 0;
    }""")
    cues = page.evaluate('take.moments')
    ids = [c['cloudIndex'] for c in cues if c['kind'] == 'cloud']
    assert sorted(ids) == list(range(len(history['clouds'])))
    assert len(cues)+1 == page.locator('#moments option').count()
    for i, cue in enumerate(cues):
        event = history['events'][cue['eventIndex']]
        if cue['kind'] == 'cloud':
            frame = history['clouds'][cue['cloudIndex']]
            assert frame['t_ms'] == cue['t_ms'] and frame['event'] == event['number']
            if frame['color'] == 'pickup' and event['action'] == 'compare_programs':
                tag, = [c for c in event['pickup_checks'] if c['cloud'] == frame['index']]
                assert '初抓 #' + ' / #'.join(map(str, tag['candidates'])) in cue['title']
        else:
            assert event['end_ms'] == cue['t_ms']
            if event.get('evaluations'):
                assert '通过' in cue['title']
        page.select_option('#moments', str(i))
        page.wait_for_function('() => !pendingDraw && cloudSlot.ready() && cameras.every(c=>c.frame.ready())')
        assert page.evaluate('[playing,selected,position]') == [False, cue['eventIndex'], cue['t_ms']]
        if cue.get('cloudIndex') is not None:
            assert page.evaluate('shownCloud') == history['clouds'][cue['cloudIndex']]['index']
        else:
            assert page.is_hidden('#ply')
        assert page.input_value('#moments') == ''
        same_tick = i+1 < len(cues) and cues[i+1]['t_ms'] == cue['t_ms']
        if cue['kind'] == 'cloud' and (same_tick or frame['color'] == 'registration'):
            # Pin by array position even if a second file has the same timestamp.
            for _ in range(2):
                page.click('#layers button[data-layer=cloud]')
            page.wait_for_function('() => !pendingDraw && cloudSlot.ready()')
            assert page.evaluate('shownCloud') == frame['index']
    print(len(cues),'keyframes: same-time clouds, actual request ends, no fabricated outcomes PASS')


def check_measurements(page, history, jump, screenshot):
    """A single-pixel return must never look like the preceding request's cloud."""
    def settle():
        page.wait_for_function('() => !pendingDraw && cloudSlot.ready() && cameras.every(c=>c.frame.ready())')

    for index in (1, 3):
        jump(index)
        settle()
        row = history['events'][index]
        assert page.evaluate('measurement.span') == row['span_mm']
        assert page.evaluate('measurement.median') == row['median_mm']
        assert page.evaluate('cloudEvent') == row['number']
        assert f"{row['valid_count']:,}" in page.inner_text('.measurement')
        assert "不是物体尺寸" in page.inner_text('.measurement')
        assert page.evaluate("""() => {
            const original = take.events[selected];
            const copy = structuredClone(original);
            copy.span_mm[0] += 5;
            return !measurementReport(copy,take.events) &&
              !measurementReport({...original,valid_count:0},take.events);
        }""")
        if index == 3:
            screenshot('replay-extents')
    jump(2)
    settle()
    event = history['events'][2]
    assert page.evaluate('measurement.xyz') == event['xyz_mm']
    assert page.evaluate('measurement.eye.map(Math.round)') == [190, 0, 600]
    assert str(event['request']['u']) in page.inner_text('#cloudInfo')
    assert page.is_hidden('#ply') and page.evaluate('shownCloud === undefined && !cloud.length')
    assert f"{event['depth_m']*1000:.1f} mm" in page.inner_text('.measurement')
    assert page.evaluate("""() => {
        const p = take.events[selected];
        for (const bad of [{valid:false},{ok:false},{xyz_mm:[0,0,0,0]},{depth_m:0}]) {
            if (measurementReport({...p,...bad},take.events)) return false;
        }
        for (const changed of [{depth_m:p.depth_m+.05},{request:{...p.request,u:0}}]) {
            if (measurementReport({...p,...changed},take.events)?.eye) return false;
        }
        const later = {...take.events[0], end_ms:p.t_ms+1};
        return !measurementReport(p,[]).eye && !measurementReport(p,[later]).eye &&
               !measurementReport(p,[...take.events,take.events[0]]).eye;
    }""")
    screenshot('replay-ray')
    old = page.locator('#plot').screenshot()
    page.click('#layers button[data-layer=cloud]')
    settle()
    assert page.locator('#plot').screenshot() != old
    page.click('#layers button[data-layer=cloud]')
    settle()
    assert page.locator('#plot').screenshot() == old and page.is_hidden('#ply')
    # At the start of a measurement a previous request's cloud may exist,
    # but its own cloud has not been sampled yet.
    page.evaluate('() => renderTime(take.events[3].t_ms,true,3)')
    settle()
    if history['events'][3]['t_ms'] < history['clouds'][1]['t_ms']:
        assert page.is_hidden('#ply') and '无对应' in page.inner_text('#cloudInfo')
    print('pixel ray, calibrated origin, ROI statistics, empty/stale views and layer isolation PASS')


def check_video_clock(page):
    """Use two real JPEGs with a synthetic capture gap, then delay the decoder."""
    canvas = page.locator('#screens figure').first.locator('canvas')
    warning = page.locator('#screens figure').first.locator('.frameLag')
    page.evaluate("""() => {
        window.initialClock = take.cameras.head_overview;
        window.startTime = position;
        take.cameras.head_overview = [20,495];
        renderTime(20,true);
    }""")
    page.wait_for_function('() => cameras[0].frame.ready()')
    assert canvas.is_visible()
    page.evaluate('renderTime(270)')
    assert page.locator('.frameLag').count() == 4 and warning.is_hidden()
    page.evaluate('renderTime(271)')
    assert warning.is_visible() and warning.inner_text() == '画面滞后 251 ms'
    assert canvas.evaluate("el=> +getComputedStyle(el).opacity") < 1
    assert page.locator('.frameLag:visible').count() == 1
    page.evaluate("""() => {
        window.realSourceFrame = source.frame;
        source.frame = async (id,index,...args) => {
            if(id==='head_overview' && index===1) await new Promise(r => {window.releaseFrame=r});
            return realSourceFrame(id,index,...args);
        };
        renderTime(495);
    }""")
    page.wait_for_function('() => !!window.releaseFrame')
    assert warning.is_visible() and warning.inner_text() == '画面滞后 475 ms'
    for w, h in [(1536,864),(1280,720),(390,844),(320,680)]:
        page.set_viewport_size(dict(width=w, height=h))
        assert warning.evaluate("""el=>{
            const r=el.getBoundingClientRect(), p=el.parentElement.getBoundingClientRect();
            return r.left>=p.left && r.right<=p.right && r.top>=p.top && r.bottom<=p.bottom;
        }"""), (w, h)
    page.set_viewport_size(dict(width=1536, height=864))
    page.evaluate('releaseFrame()')
    page.wait_for_function('() => cameras[0].frame.ready()')
    assert warning.is_hidden() and canvas.evaluate("el=> +getComputedStyle(el).opacity") == 1
    page.evaluate('renderTime(400,true)')
    page.wait_for_function('() => cameras[0].frame.ready()')
    assert warning.inner_text() == '画面滞后 380 ms'
    page.evaluate('renderTime(19,true)')
    assert canvas.is_hidden() and warning.is_hidden()
    page.evaluate("""() => {
        source.frame = realSourceFrame;
        take.cameras.head_overview = initialClock;
        renderTime(startTime,true);
        delete window.realSourceFrame; delete window.initialClock;
        delete window.startTime; delete window.releaseFrame;
    }""")
    page.wait_for_function('() => cameras.every(c => c.frame.ready()) && cloudSlot.ready()')
    print('video clock: 250/251 ms, per-camera gap, slow decode, seeks and recovery PASS')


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
            assert page.locator('#events button').count() == len(history['events'])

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

            check_video_clock(page)
            check_story(page, history, screenshot, out)
            check_keyframes(page, history)
            checked = False
            if any(e.get('pickup_checks') for e in history['events']):
                check_pickups(page, history, screenshot)
                # The three-option demonstration also exercises the full set
                # of pose, timing, projection, feedback and measurement controls.
                checked = not any(len(e.get('evaluations', [])) == 3 for e in history['events'])
            for index, event in enumerate(history['events'][:-1]):
                views = event.get('inspection', {}).get('views', [])
                if len(views) == 4 and event.get('geometry'):
                    check_inspection(page, event, index, screenshot)
                    checked = True
                    break
            if any(event.get('load_check') for event in history['events']):
                check_load(page, history, screenshot)
                checked = True
            if checked:
                readonly(requests, failures, folder)
                return
            assert len(history['events']) == 8
            check_timing(page, history, screenshot)
            check_measurements(page, history, jump, screenshot)
            jump(1)
            settled()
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
            check_pose_overlays(page, history)
            check_projection(page, history, out)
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
            page.get_by_text('查看路径投影', exact=True).click()
            page.wait_for_selector('#savePlot:enabled')
            projected = page.locator('#projected canvas')
            page.select_option('#projected select', 'table_side')
            page.wait_for_selector('#savePlot:enabled')
            before = projected.screenshot()
            if out:
                page.locator('#projected').screenshot(path=out/'projected-motion.png')
            page.get_by_text('左臂实测', exact=True).click()
            assert projected.screenshot() != before
            page.click('#closePlot')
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
            check_missing_feedback(page, middle)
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
                page.click('#timingOpen')
                assert page.locator('#timing, #timingChart, #timingStats').evaluate_all(
                    'els => els.every(el => el.scrollWidth <= el.clientWidth+2)')
                if width == 390:
                    screenshot('timing-mobile')
                page.keyboard.press('Escape')
            page.click('#next')
            assert page.inner_text('#execution') == '已实动'
            page.click('#prev')
            assert page.inner_text('#execution') == '未实动'
            if folder:
                check_archives(page, history)
            readonly(requests, failures, folder)
            print(len(requests), 'GETs only; ROI, layers, candidates, feedback curves, synchronized scrub, AVI and PLY PASS')
        finally:
            browser.close()


def check_pose_overlays(page, history):
    """Explicit RPY, including nonvertical and mirrored poses, no implied opening."""
    import numpy as np
    from scipy.spatial.transform import Rotation

    rng = np.random.default_rng(175)
    angles = np.vstack(([[0., 0, 0], [30., 90, 55], [-120., -90, 0]], rng.uniform(-180,180,(64,3))))
    pose = history['events'][5]['request']['programs'][0]['actions'][2]
    xyz = pose['target_xyz_mm']
    rows = [dict(xyz_mm=xyz, rpy_deg=r.tolist(), jaw_mm=i+10) for i,r in enumerate(angles)]
    glyphs = page.evaluate('rows => rows.map(jawGlyph)', rows)
    matrices = Rotation.from_euler('xyz', angles, degrees=True).as_matrix()
    for row, glyph, m in zip(rows, glyphs, matrices):
        half = m[:, 1]*row['jaw_mm']/2
        np.testing.assert_allclose(glyph['tips'], [xyz-half, xyz+half], atol=1e-10)
        np.testing.assert_allclose(glyph['tail'], xyz+m[:, 2]*32, atol=1e-10)
    assert page.evaluate('jawGlyph({xyz_mm:[0,0,0]})') is None
    assert page.evaluate("""() => recordedPoses({request:{waypoints:[
        {xyz_mm:[2,1,0]}, {xyz_mm:[0,1,2],rpy_deg:[0,0,0]}]}}).length""") == 1
    for action in ('evaluate_grasps', 'inspect_grasps'):
        event = dict(action=action, request=dict(arm='right', candidates=[
            dict(xyz_mm=xyz, rpy_deg=[0,0,angle], opening_mm=60) for angle in [0,90]]))
        assert page.evaluate("""event => {
            showCandidates(event);
            const result = [...candidates.values()].map(g => [g.name, g.pose.arm, g.pose.rpy_deg[2], g.pose.jaw_mm]);
            showCandidates(take.events[selected]);
            showDetail(take.events[selected]);
            return result;
        }""", event) == [['#0', 'right', 0, 60], ['#1', 'right', 90, 60]]
    assert page.locator('.posePicker').count() == 3
    select = page.locator('.posePicker').first
    select.select_option('1')
    page.wait_for_selector('.poseHint:visible')
    assert page.evaluate('candidates.get(0).pose.xyz_mm') == xyz
    assert not page.evaluate('jawGlyph(candidates.get(0).pose).known')
    page.get_by_text('查看路径投影', exact=True).click()
    page.wait_for_selector('#savePlot:enabled')
    overlay = page.locator('#projected canvas')
    before = overlay.screenshot()
    page.get_by_role('button', name='请求夹姿', exact=True).click()
    assert overlay.screenshot() != before
    page.click('#closePlot')
    select.select_option('')
    page.wait_for_selector('.poseHint', state='hidden')
    page.click('#jawView')
    page.wait_for_selector('.poseHint:visible')
    page.click('#jawView')
    page.wait_for_selector('.poseHint', state='hidden')


def check_timing(page, history, screenshot):
    """Concurrent events count once. A sealed partial action has no known finish."""
    test = dict(duration_ms=1000, events=[
        dict(t_ms=50, end_ms=270), dict(t_ms=80, end_ms=150), dict(t_ms=220, end_ms=300),
        dict(t_ms=500, end_ms=900, steps=[{}, dict(gap_ms=17.1), dict(gap_ms=3.)]),
    ])
    schedule = page.evaluate('data => requestSchedule(data)', test)
    assert schedule['covered'] == 650 and schedule['gaps'] == 200
    assert schedule['longestGap'] == dict(index=3, start=300, ms=200)
    assert schedule['longestStepGap'] == dict(index=3, start=500, ms=17.1, step=1)
    for changed in (dict(dropped=1), dict(event_count=5),
                    dict(events=test['events']+[dict(t_ms=912, end_ms=1000, code='IN_PROGRESS')])):
        partial = page.evaluate('data => requestSchedule(data)', {**test, **changed})
        assert partial['covered'] is partial['gaps'] is partial['longestGap'] is None
        assert all(row['gap'] is None for row in partial['rows'])
    assert partial['rows'][-1]['duration'] is None
    page.click('#timingOpen')
    assert page.locator('#timingChart button').count() == len(history['events'])
    assert not page.is_visible('#timingWarning')
    assert '候选对比' in page.inner_text('#timingChart')
    steps = history['events'][6]['steps']
    previous = max(range(1, len(steps)), key=lambda i: steps[i]['gap_ms'])
    assert f'第 {previous} → {previous+1} 步' in page.inner_text('#timingStats')
    screenshot('request-timing')
    gap = page.evaluate('take.schedule.longestGap')
    if gap:
        page.get_by_role('button', name='请求间隔合计', exact=False).click()
        assert int(page.input_value('#seek')) == gap['start']
        assert page.locator('#events button').nth(gap['index']).get_attribute('aria-current') is None
        page.click('#timingOpen')
    page.click('#timingChart [data-event="5"]')
    assert int(page.input_value('#seek')) == history['events'][5]['t_ms']
    assert page.locator('#events button').nth(5).get_attribute('aria-current') == 'true'
    page.click('#timingOpen')
    page.get_by_role('button', name='最长步间隔', exact=False).click()
    assert page.locator('#events button').nth(6).get_attribute('aria-current') == 'true'
    assert '释放后复核' in page.inner_text('#detail') and '与上一步间隔' in page.inner_text('#detail')


def check_missing_feedback(page, middle):
    """No invented trace segment, marker, active step or grip during a sampling gap."""
    result = page.evaluate("""start => {
        const original = take.samples, saved = position;
        const held = original.find(s => s.t_ms === start);
        const calls = [];
        const ctx = {beginPath(){}, stroke(){}, moveTo(){calls.push('M')}, lineTo(){calls.push('L')}};
        try {
            take.samples = [0,250,501,530,600,620].map((dt,i) =>
                ({t_ms:start+dt, left:i===4 ? null : {xyz_mm:[i,0,0]}}));
            trace(ctx, p=>p, 'left', 'black', 0, take.samples.length-1, 1);
            take.samples = [held, {...held, t_ms:start+501}];
            function at(ms) {
                renderTime(start+ms, true);
                return [sampleIndex, $('#stage').textContent,
                        !!$('[data-field=pads] td.good'), !!$('.stageJump.active')];
            }
            const before = at(250), gap = at(251);
            $('#chartToggle').click();
            const label = $('#signals .left').textContent;
            $('#chartToggle').click();
            return {path:calls.join(''), before, gap, label, after:at(501)};
        } finally {
            take.samples = original;
            renderTime(saved, true);
        }
    }""", middle)
    assert result['path'] == 'MLMLM'
    assert result['before'][2:] == result['after'][2:] == [True, True]
    assert result['gap'][0] < 0 and result['gap'][1:] == ['采样中断', False, False]
    assert '—' in result['label']


def check_projection(page, history, out):
    """Use the recorded calibration independently, not live cameras or hardcoded pixels."""
    import numpy as np
    from PIL import Image

    exposure, pixel, compare = (history['events'][i] for i in (0, 2, 5))
    head = exposure['calibration']['head_overview']
    uv = page.evaluate('([cam, p]) => recordedProjector(cam)(p)', [head, pixel['xyz_mm']])
    np.testing.assert_allclose(uv, [pixel['request'][k]+.5 for k in ('u', 'v')], atol=1e-4)
    assert page.evaluate('cam => recordedProjector(cam)([190,0,1300])', head) is None
    assert page.evaluate('recordedProjector({})') is None
    page.get_by_text('查看路径投影', exact=True).click()
    page.wait_for_selector('#savePlot:enabled')
    assert '实测' not in page.inner_text('#projected .options')
    canvas = page.locator('#projected canvas')
    for cam in ('head_overview', 'table_side'):
        page.select_option('#projected select', cam)
        page.wait_for_selector('#savePlot:enabled')
        camera = exposure['calibration'][cam]
        pose = np.array(camera['T_world_cam'])
        hit = np.array(compare['collision']['xyz_mm']) / 1000
        q = np.array(camera['K']) @ pose[:3, :3].T @ (hit - pose[:3, 3])
        x, y = np.rint(q[:2]/q[2]).astype(int)
        assert 0 <= x < 640 and 0 <= y < 480
        with page.expect_download() as png:
            page.click('#savePlot')
        assert png.value.suggested_filename.endswith(f'-5-{cam}.png')
        with Image.open(png.value.path()) as image:
            assert image.size == (640, 514)
            r, g, b = image.convert('RGB').getpixel((x, y))
            assert r > 190 and g < 65 and b < 110, (cam, x, y, r, g, b)
        if out:
            png.value.save_as(out/('projection-'+cam+'.png'))
        before = canvas.screenshot()
        page.locator('#projected .options button').first.click()
        assert canvas.screenshot() != before
        page.locator('#projected .options button').first.click()
    page.keyboard.press('Escape')
    page.wait_for_selector('#projected', state='hidden')
    assert not page.locator('#candidates [aria-pressed=false]').count()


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
    parser.add_argument('--fixture', type=Path, help='directory of a run_example, holder recheck or two-view inspection take')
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
