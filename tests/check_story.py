"""Exercise the same storyboard on a file bundle and an isolated GET-only server."""
from PIL import Image


def check_story(page, history, screenshot, out):
    def ready():
        page.wait_for_selector('#story[open] #storySave:enabled')

    assert page.locator('#storyOpen').count() == 1
    assert page.evaluate("""() => {
        const steps = [{arm:'left',stage:'close'}];
        const e = {number:21, t_ms:5, end_ms:40, action:'execute_program',ok:true,
                   executed:true,steps};
        const s = {t_ms:15,arm:'left',stage:'close',step:0,left:{xyz_mm:[1,2,3],jaw_mm:23}};
        const rows = (events=[e],samples=[s]) => storyRows({duration_ms:60,events,samples});
        const stages = (...args) => rows(...args).filter(x=>x.kind==='sample');
        const step = stages([e],[s,{...s,t_ms:35}]);
        if (step.length!==1 || step[0].t_ms!==35 || step[0].start!==15 ||
            !step[0].label.includes('23.0') || step[0].step!==0) return false;
        for (const change of [{executed:false},{executed:null},{preflight:'physics'},
                 {end_ms:undefined},{code:'IN_PROGRESS'},{action:'compare_programs'}]) {
            if (stages([{...e,...change}]).length) return false;
        }
        for (const change of [{arm:'right'},{stage:'planning'},{step:1},
                    {left:null},{t_ms:41},{t_ms:4}]) {
            if (stages([e],[{...s,...change}]).length) return false;
        }
        if (stages([e,{...e,number:22}]).length || stages([e],[s,s]).length) return false;
        const pending = rows([{...e,end_ms:undefined}]);
        const compare = rows([{...e,action:'compare_programs',executed:false,evaluations:[{ok:false}]}]);
        const diag=rows([{...e,preflight:'physics',evaluations:[{ok:true}]}])[0];
        if (diag.label.includes('含实动') || diag.label.includes('预检') || !diag.label.includes('诊断')) return false;
        return pending.length===1 && pending[0].kind==='open' && !pending[0].label.includes('成功') &&
          compare[0].label.includes('0/1') && compare[0].tone==='bad' &&
          storyImage([3,25,50],step[0])===1 && storyImage([3,40],step[0])===-1 &&
          storyImage([1,34],{t_ms:290})===-1 && storyImage([291],{t_ms:290})===-1;
    }""")
    rows = page.evaluate('storyRows(take)')
    events = history['events']
    assert len([row for row in rows if row['kind']=='receipt']) == len(events)
    assert [r['t_ms'] for r in rows] == sorted(r['t_ms'] for r in rows)
    stages = [r for r in rows if r['kind'] == 'sample']
    for row in stages:
        event = events[row['eventIndex']]
        assert event['executed'] and event['t_ms'] <= row['start'] <= row['t_ms'] <= event['end_ms']
        step = event['steps'][row['step']]
        samples = [r for r in history['samples'] if event['t_ms'] <= r['t_ms'] <= event['end_ms']
                   and r.get('stage') == step['stage'] and r.get('step') == row['step']
                   and r.get('arm') == step['arm']]
        assert row['t_ms'] == samples[-1]['t_ms']
    page.click('#storyOpen')
    ready()
    assert not page.evaluate('playing')
    assert page.locator('#storyGrid button').count() == min(12, len(rows))
    visited = []
    while True:
        cards = page.locator('#storyGrid button')
        for card in cards.all():
            when = int(card.get_attribute('data-ms'))
            index = int(card.get_attribute('data-frame'))
            r = rows[len(visited)]
            assert r['t_ms'] == when
            if index >= 0:
                ts = history['cameras']['head_overview']
                assert ts[index] <= when and when-ts[index] <= 250
                assert index+1 == len(ts) or ts[index+1] > when
                assert r['kind'] != 'sample' or ts[index] >= r['start']
                assert card.get_attribute('data-loaded') == 'true'
            visited.append(when)
        if page.is_disabled('#storyNext'):
            break
        page.click('#storyNext')
        ready()
    assert visited == [row['t_ms'] for row in rows]
    page.select_option('#storyScope', 'receipt')
    ready()
    assert page.locator('#storyGrid button').count() == min(12, len(events))
    if stages:
        page.select_option('#storyScope', 'sample')
        ready()
        assert page.locator('#storyGrid button').count() == min(12, len(stages))
        for width, height in [(1920,1080), (1366,768), (1280,720), (960,720),
                              (768,864), (640,720), (390,844), (320,680)]:
            page.set_viewport_size(dict(width=width,height=height))
            assert page.locator('#story,#storyGrid,#story .heading').evaluate_all(
                'els=>els.every(e=>e.scrollWidth<=e.clientWidth+1)'), (width,height)
            assert page.locator('#storyGrid button').evaluate_all(
                'els=>els.every(e=>e.clientHeight>=e.firstChild.clientHeight-1 && e.clientHeight>135)'), (width,height)
            if width in (1920,390):
                screenshot(f'story-{width}')
        page.set_viewport_size(dict(width=1536,height=864))
        with page.expect_download() as png:
            page.click('#storySave')
        saved = png.value
        assert saved.suggested_filename.endswith('.png')
        with Image.open(saved.path()) as image:
            assert image.format=='PNG' and image.width>=1280 and image.height>=560
            assert max(hi-lo for lo,hi in image.convert('RGB').getextrema()) > 100
        if out:
            saved.save_as(out/'story.png')
        # Superseded decoders must not paint the new camera. Missing data
        # stays missing; a failed picture never takes another frame's place.
        page.evaluate("""() => {
            window.savedFrame = source.frame;
            source.frame = async (id,...rest) => {
                if (id==='left_wrist') throw Error('missing');
                if (id==='right_wrist') await new Promise(r=>setTimeout(r,80));
                return savedFrame(id,...rest);
            };
        }""")
        page.select_option('#storyCam','right_wrist')
        page.select_option('#storyCam','left_wrist')
        ready()
        assert page.locator('#storyGrid [data-loaded=true]').count() == 0
        page.evaluate('() => {source.frame=window.savedFrame;delete window.savedFrame}')
        page.select_option('#storyCam','table_side')
        ready()
        assert page.locator('#storyGrid [data-loaded=true]').count() >= 1
        page.locator('#storyGrid button').first.click()
        page.wait_for_function("() => !pendingDraw && cameras.every(c=>c.frame.ready()) && cloudSlot.ready()")
        assert page.evaluate('[selected,position,sampleIndex>=0,playing]') == [
            stages[0]['eventIndex'],stages[0]['t_ms'],True,False]
        assert not page.is_visible('#story')
    else:
        assert page.locator('#storyScope option[value=sample]').is_disabled()
        page.click('#storyClose')
    page.set_viewport_size(dict(width=1536, height=864))
    page.evaluate('() => renderTime(0,true)')
    print(len(events), 'receipts +', len(stages), 'measured stages; exact clocks, pages, camera isolation, PNG PASS')
