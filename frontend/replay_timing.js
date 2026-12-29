'use strict';

// Closed wall-clock intervals of recorded requests, not predicted phases.
// The input events have already been sorted by their logged start times.
function requestSchedule(recording) {
  const { duration_ms: total, events } = recording;
  let complete = !recording.dropped && !recording.error && recording.status !== 'error' &&
    (recording.event_count == null || recording.event_count === events.length);
  let covered = 0, gaps = 0, end = 0, longestGap, longestStepGap, slowest;
  const rows = events.map((event, index) => {
    const { t_ms: start, end_ms: stop } = event;
    const finished = event.code !== 'IN_PROGRESS' && stamp(stop) && start <= stop && stop <= total;
    const duration = finished ? stop-start : null;
    const gap = index ? Math.max(0, start-end) : 0;
    if (!finished) complete = false;
    else {
      covered += Math.max(0, stop - Math.max(start, end));
      end = Math.max(end, stop);
      gaps += gap;
      if (gap && (!longestGap || gap > longestGap.ms)) longestGap = { ms: gap, index, start: start-gap };
      if (!slowest || duration > slowest.ms) slowest = { ms: duration, index, start };
    }
    for (const [step, entry] of list(event.steps).entries()) {
      const ms = entry?.gap_ms;
      if (step && finite(ms) && ms >= 0 && (!longestStepGap || ms > longestStepGap.ms)) {
        longestStepGap = { ms, index, step, start };
      }
    }
    return {index, start, duration, gap};
  });
  // Missing events or unknown ends can manufacture an apparent idle period.
  // Never attribute a gap to a model, a user or a particular queue.
  if (!complete || !events.length) {
    covered = gaps = longestGap = null;
    for (const row of rows) row.gap = null;
  }
  return {rows, complete, covered, gaps, longestGap, longestStepGap, slowest};
}

// Build one list for manual review and movie inserts. Array positions refer
// to the normalized timeline, never the file number or an assumed frame rate.
function reviewMoments({duration_ms, events, clouds}) {
  const points = [], byNumber = new Map();
  events.forEach((event, eventIndex) => {
    if (!stamp(event.number)) return;
    byNumber.set(event.number, byNumber.has(event.number) ? null : {event, eventIndex});
  });
  clouds.forEach((frame, cloudIndex) => {
    const entry = byNumber.get(frame.event);
    if (!entry || !stamp(frame.count) || !frame.count || !stamp(frame.t_ms)) return;
    const {event,eventIndex} = entry;
    if (frame.t_ms < event.t_ms || frame.t_ms > duration_ms ||
        (stamp(event.end_ms) && frame.t_ms > event.end_ms)) return;
    let name = frame.source || '点云';
    if (frame.color === 'pickup') {
      entry.checks ??= pickupReports(event, clouds);
      const report = entry.checks.find(r => r.frame === frame);
      if (report) name = '初抓 ' + report.label;
    }
    const cue = {kind:'cloud', t_ms:frame.t_ms, eventIndex, cloudIndex,
      title:join('#'+event.number, name, 'C'+frame.index)};
    points.push(cue);
    // A comparison result applies to all candidates. Only its raw
    // exposure, never the last candidate file, can illustrate that result.
    if (event.action !== 'compare_programs' || frame.color !== 'pickup') entry.last = cue;
  });
  for (const entry of byNumber.values()) {
    if (!entry) continue;
    const {event,eventIndex,last} = entry;
    const t = event.end_ms;
    if (typeof event.ok !== 'boolean' || event.code === 'IN_PROGRESS' ||
        !stamp(t) || t < event.t_ms || t > duration_ms) continue;
    const rows = list(event.evaluations);
    const result = !event.ok ? event.code || '失败' : rows.length ?
      rows.filter(r=>r?.ok === true).length+'/'+rows.length+' 通过' : '成功';
    if (last?.t_ms === t) {
      last.title = join(last.title, result);
    } else if (!last || !event.ok || rows.length || list(event.steps).length || list(event.paths).length) {
      points.push({kind:'response', t_ms:t, eventIndex, cloudIndex:last?.cloudIndex ?? null,
        title:join('#'+event.number, term(event.action), result)});
    }
  }
  return points.sort((a,b) => a.t_ms-b.t_ms || a.eventIndex-b.eventIndex);
}

function buildMoments() {
  const select = $('#moments');
  const options = document.createDocumentFragment();
  const title = new Option('关键帧 '+take.moments.length,'');
  title.disabled = true;
  options.append(title);
  take.moments.forEach((m,i) => options.append(new Option(join(clock(m.t_ms),m.title),String(i))));
  select.replaceChildren(options);
  select.value = '';
  select.disabled = !take.moments.length;
  select.onchange = () => {
    const key = select.value;
    select.value = '';
    if (key) goMoment(Number(key));
  };
}

function goMoment(index) {
  const cue = take?.moments[index];
  if (!cue) return;
  play(false);
  if (cue.cloudIndex != null && !layers.cloud) $('#layers [data-layer=cloud]').click();
  renderTime(cue.t_ms, true, cue.eventIndex, cue.cloudIndex ?? -1);
  if (!showOptics && cue.cloudIndex != null && inspection) $('#optics')?.click();
  return cue.title;
}

function showTiming() {
  if (!take) return;
  play(false);
  const dialog = $('#timing'), stats = $('#timingStats'), chart = $('#timingChart');
  const {rows, complete, covered, gaps, longestGap, longestStepGap, slowest} = take.schedule;
  stats.replaceChildren();
  chart.replaceChildren();
  const total = Math.max(1, take.duration_ms);
  const ms = value => !finite(value) || value < 0 ? '—' :
    value >= 1000 ? (value/1000).toFixed(3) + ' s' : +value.toFixed(2) + ' ms';

  function locate({index, start, step}) {
    dialog.close();
    // Jumping to the gap before a request must not select its future result.
    renderTime(start, true, start < take.events[index].t_ms ? undefined : index);
    if (step != null) {
      const row = detail.querySelector('li[data-step="' + step + '"]');
      if (row) {
        row.scrollIntoView({block: 'nearest'});
        row.querySelector('.stageJump')?.click();
      }
    }
  }
  function metric(label, value, note, target) {
    const cell = el(target ? 'button' : 'div');
    cell.append(el('span', label), el('strong', ms(value)), el('small', note));
    if (target) cell.onclick = () => locate(target);
    stats.append(cell);
  }
  const ref = target => target ? '#' + take.events[target.index].number : '';
  metric('请求覆盖', covered, '并发区间只计一次');
  metric('请求间隔合计', gaps, longestGap ? '最长 ' + ms(longestGap.ms) + ' ↗' : '不计片头片尾', longestGap);
  metric('最长已完成请求', slowest?.ms, slowest ? ref(slowest)+' '+term(take.events[slowest.index].action)+' ↗' : '', slowest);
  metric('最长步间隔', longestStepGap?.ms, longestStepGap ?
    ref(longestStepGap)+' 第 '+longestStepGap.step+' → '+(longestStepGap.step+1)+' 步 ↗' : '无间隔记录', longestStepGap);
  $('#timingWarning').hidden = complete;
  $('#timingSpan').textContent = clock(0, false)+' — '+clock(take.duration_ms);
  const head = el('div', '', 'timeRow timeHead');
  head.append(el('span', '请求 / 开始时间'), el('span', '录制时间轴'), el('span', '请求用时'), el('span', '规划计时'));
  chart.append(head);
  for (const row of rows) {
    const event = take.events[row.index];
    const name = term(event.action) || '事件';
    const button = el('button', '', 'timeRow');
    button.dataset.event = row.index;
    const id = el('span', '#'+event.number+' '+name);
    id.append(el('small', clock(row.start)));
    const track = el('span', '', 'timeTrack');
    function segment(start, length, cls) {
      const bar = el('i', '', cls);
      bar.style.left = clamp(start/total*100, 0, 100) + '%';
      bar.style.width = length/total*100 + '%';
      track.append(bar);
    }
    if (row.gap) segment(row.start-row.gap, row.gap, 'before');
    segment(row.start, row.duration ?? 0, statusClass(event.ok));
    const elapsed = row.duration == null ? '未知' : ms(row.duration);
    button.append(id, track, el('span', elapsed), el('span', ms(event.planning_ms)));
    button.title = join(name, clock(row.start), elapsed, row.gap && '之前间隔 '+ms(row.gap), event.code);
    button.onclick = () => locate(row);
    chart.append(button);
  }
  dialog.showModal();
  chart.scrollTop = 0;
}
