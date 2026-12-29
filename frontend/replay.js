'use strict';

const $ = selector => document.querySelector(selector);
const list = value => Array.isArray(value) ? value : [];
const clamp = (value, min, max) => Math.max(min, Math.min(value, max));
const finite = Number.isFinite;
const stamp = value => Number.isSafeInteger(value) && value >= 0;
const SAMPLE_GAP_MS = 250;
const MISSING_SAMPLE = -3;
const point = p => Array.isArray(p) && finite(p[0]) && finite(p[1]) && finite(p[2]);
const number = n => finite(n) ? n.toFixed(1) : '—';
const statusClass = ok => ok === true ? 'good' : ok === false ? 'bad' : 'unknown';
const outcome = ok => ok === true ? '成功' : ok === false ? '失败' : '未完成';
const armName = arm => arm === 'left' ? '左臂' : arm === 'right' ? '右臂' : arm === 'both' ? '双臂' : arm || '';
const terms = {
  planning: '规划', fusion: '点云融合', pixel_to_3d: '像素反投影', move_spline: '样条轨迹',
  look: '采集画面', observe: '观测',
  analyze_region: '区域分析', get_pointcloud: '获取点云', measure_geometry: '几何测量', capture: '采集画面',
  compare_programs: '候选对比', preview_trajectory: '轨迹预检', execute_program: '执行程序', check_reachability: '可达性检查',
  evaluate_grasps: '夹姿评估', evaluate_grasp: '夹姿评估', inspect_grasps: '夹姿近拍评估',
  plan_grasp: '抓取规划', move_trajectory: '轨迹运动', trajectory: '轨迹运动',
  step: '单步运动', gripper: '夹爪控制', inspect: '腕部近拍', scan_return: '扫描回位', scan: '点云融合',
  approach: '接近', verify: '复核', preflight: '运动预检', move_arc: '弧线运动', move_linear: '直线运动',
  move_pose: '指定位姿', move_guarded: '保护接触', push: '推移', press: '按压', retreat: '上退',
  standby: '待机', set: '调整开度', open: '释放', close: '夹持', assert_grasp: '确认夹持', return_home: '回位',
};
const term = key => Object.hasOwn(terms, key) ? terms[key] : key || '';
const join = (...values) => values.filter(Boolean).join(' · ');
function el(tag, text, className) {
  const node = document.createElement(tag);
  if (text != null) node.textContent = text;
  if (className) node.className = className;
  return node;
}
function label(button, name) {
  button.title = name;
  button.setAttribute('aria-label', name);
}
function clock(ms, precise = true) {
  const pad = n => String(n).padStart(2, '0');
  const seconds = Math.floor(ms / 1000);
  const base = pad(Math.floor(seconds / 60)) + ':' + pad(seconds % 60);
  return precise ? base + '.' + String(ms % 1000).padStart(3, '0') : base;
}
function dateTime(iso) {
  const date = new Date(iso);
  return finite(date.getTime()) ? date.toLocaleString('sv-SE') : '时间未知';
}
function notice(text = '') {
  $('#notice').textContent = text;
  $('#notice').hidden = !text;
}
function empty(title, message = '') {
  $('main').hidden = true;
  $('#empty').hidden = false;
  $('#emptyTitle').textContent = title;
  $('#emptyText').textContent = message;
}

// Both plain timestamp arrays (video) and timestamped records use a floor
// lookup. In particular, -1 means "not yet", never a frame from the future.
function indexAt(rows, ms) {
  let lo = 0, hi = rows.length;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if ((rows[mid].t_ms ?? rows[mid]) <= ms) lo = mid + 1;
    else hi = mid;
  }
  return lo - 1;
}
const picker = $('#recording');
const seek = $('#seek');
let session, take, selected = -1, sampleIndex = -1, position = 0, playing = false;
let source;

// One worker per camera plus one for the cloud. During ordinary playback
// finish the in-flight decode, skipping all queued frames but the newest.
// A scrub or a change of recording invalidates even the in-flight result.
function mediaSlot(load, paint, clear) {
  let target = -1, last = -1, active, failed = false;
  async function pump() {
    if (active || target < 0 || target === last) return;
    const index = target;
    active = new AbortController();
    const { signal } = active;
    let data;
    try {
      data = await load(index, signal);
      if (!signal.aborted) {
        paint(data, index);
        last = index;
        failed = false;
      }
    } catch (err) {
      if (!signal.aborted) {
        last = index;
        failed = true;
        clear(err.message || '读取失败', true);
      }
    } finally {
      data?.close?.();
      active = null;
      pump();
    }
  }
  const request = (index, jump = false) => {
    if (index === target && !(jump && (failed || index < 0))) return;
    target = index;
    if (jump || index < 0) {
      active?.abort();
      last = -1;
      failed = false;
      clear(index < 0 ? '' : '读取中…');
    }
    pump();
  };
  // The offline movie exporter waits for the exact requested frame. Never
  // take a screenshot of an old image just because disk decoding was slow.
  request.ready = () => {
    if (active || target !== last) return false;
    if (failed) throw new Error('录制帧或点云读取失败');
    return true;
  };
  return request;
}

const cameras = [
  ['head_overview', '头部全局'], ['table_side', '台面侧视'], ['left_wrist', '左腕'], ['right_wrist', '右腕'],
].map(([id, name], i) => {
  const figure = $('#camera').content.firstElementChild.cloneNode(true);
  const find = selector => figure.querySelector(selector);
  const canvas = find('canvas'), picture = find('.picture'), avi = find('.avi'), time = find('time');
  const message = find('.picture span'), lag = find('.frameLag');
  let shown;
  // A camera may stall while feedback or other cameras keep advancing.
  // Measure the JPEG actually on screen, not the next one still decoding.
  function syncLag() {
    const ms = shown === undefined ? 0 : position - shown;
    const hide = ms <= SAMPLE_GAP_MS;
    if (lag.hidden !== hide) lag.hidden = hide;
    if (!hide) lag.textContent = '画面滞后 ' + ms + ' ms';
  }
  find('b').textContent = '0' + (i + 1);
  find('strong').textContent = name;
  label(avi, '下载' + name + ' AVI');
  avi.onclick = () => download(id, name);
  find('.expand').onclick = picture.onclick = () => enlarge(figure.classList.contains('large') ? null : figure);
  $('#screens').append(figure);
  const frame = mediaSlot(async (index, signal) => {
    const blob = await source.frame(id, index, signal);
    if (signal.aborted) return;
    try { return await createImageBitmap(blob); }
    catch { throw new Error('画面解码失败'); }
  }, (image, index) => {
    if (canvas.width !== image.width) canvas.width = image.width;
    if (canvas.height !== image.height) canvas.height = image.height;
    canvas.getContext('2d').drawImage(image, 0, 0);
    canvas.hidden = false;
    message.hidden = true;
    shown = take.cameras[id][index];
    syncLag();
    time.textContent = clock(shown);
    time.title = `第 ${index + 1} 帧 · ${time.textContent}`;
  }, (text, error) => {
    shown = undefined;
    lag.hidden = true;
    canvas.hidden = true;
    message.hidden = false;
    message.classList.toggle('bad', !!error);
    message.textContent = text || (take?.cameras[id].length ? '首帧 ' + clock(take.cameras[id][0]) : '无录制画面');
    time.textContent = time.title = '';
  });
  return { id, name, figure, avi, picture, expand: find('.expand'), frame, syncLag };
});
function enlarge(focus) {
  for (const { name, figure, picture, expand } of cameras) {
    const large = figure === focus;
    figure.hidden = !!focus && !large;
    figure.classList.toggle('large', large);
    expand.querySelector('use').setAttribute('href', large ? '#collapse' : '#expand');
    label(expand, large ? '恢复四画面（Esc）' : '放大' + name);
    picture.setAttribute('aria-label', expand.title);
  }
}
function enableDownloads(busy) {
  for (const { id, avi } of cameras) avi.disabled = busy || !take?.cameras[id].length;
}
async function download(id, name) {
  const { signal } = session;
  enableDownloads(true);
  try {
    const file = await source.video(id);
    if (signal.aborted) return;
    if (!file.size || /json|text/.test(file.type)) throw new Error('视频文件异常');
    const link = el('a');
    link.download = take.id + '-' + id + '.avi';
    link.href = URL.createObjectURL(file);
    link.click();
    setTimeout(() => URL.revokeObjectURL(link.href), 10000);
  } catch (err) {
    if (!signal.aborted) notice(name + '下载失败：' + err.message);
  } finally {
    if (!signal.aborted) enableDownloads(false);
  }
}

// Event selection is shared by the list, timeline and spatial viewer.
const events = $('#events'), markers = $('#markers'), detail = $('#detail');
const candidates = new Map();
const palette = ['#d67705', '#2967da', '#ba4093', '#60920e', '#ab5322', '#11799c'];
function buildEvents() {
  events.replaceChildren();
  markers.replaceChildren();
  let failures = 0;
  take.events.forEach((event, index) => {
    const count = list(event.evaluations).length;
    const passed = list(event.evaluations).filter(candidate => candidate?.ok).length;
    const tone = statusClass(count ? passed > 0 : event.ok);
    if (tone === 'bad') failures++;
    const row = el('button');
    const name = join(term(event.action) || '事件', armName(event.arm));
    row.title = join(clock(event.t_ms), event.action, event.code, event.message);
    row.append(el('i', '', 'eventDot ' + tone), el('time', clock(event.t_ms)), el('span', name, 'eventName'),
               el('span', count ? passed + '/' + count + ' 通过' : outcome(event.ok), 'eventStatus ' + tone));
    row.onclick = () => goEvent(index);
    events.append(row);
    const mark = el('i', '', 'eventDot ' + tone);
    mark.style.left = (take.duration_ms ? Math.min(1, event.t_ms / take.duration_ms) * 100 : 0) + '%';
    markers.append(mark);
  });
  $('#eventCount').textContent = take.events.length;
  $('#storyOpen').disabled = $('#timingOpen').disabled = !take.events.length;
  $('#failCount').textContent = failures ? failures + ' 项失败' : '';
  if (!take.events.length) events.append(el('p', '本次录制没有事件', 'placeholder'));
}
function showCandidates(event) {
  const keys = $('#candidates');
  keys.replaceChildren();
  candidates.clear();
  const paths = event?.paths || [];
  const rows = list(event?.evaluations).filter(Boolean);
  const groupFor = index => {
    if (!candidates.has(index)) {
      const i = candidates.size;
      const hue = stamp(index) ? index : i;
      const color = palette[hue] || `hsl(${(hue * 137.5) % 360} 67% 42%)`;
      candidates.set(index, { index, color, visible: true, paths: [], poses: [] });
    }
    return candidates.get(index);
  };
  // Keep evaluation-only candidates (e.g. a rejection before any curve).
  for (const [i, row] of rows.entries()) groupFor(row.index ?? i).row = row;
  for (const path of paths) groupFor(path.candidate ?? path.label).paths.push(path);
  for (const pose of recordedPoses(event)) {
    const group = groupFor(pose.index);
    group.poses.push(pose);
    if (pose.step == null) group.pose = pose;
    if (event.action === 'evaluate_grasp') group.row = event;
  }
  keys.hidden = !candidates.size;
  if (!candidates.size) return;
  const comparison = ['compare_programs', 'evaluate_grasp', 'evaluate_grasps', 'inspect_grasps'].includes(event.action);
  keys.append(el('span', comparison ? '候选' : event.action === 'execute_program' ? '提交' : '路径'));
  for (const [index, group] of candidates) {
    const button = el('button');
    const swatch = el('i');
    swatch.style.color = group.color;
    const arms = new Set([...group.paths, ...group.poses].map(p => armName(p.arm)).filter(Boolean));
    group.name = stamp(index) ? (comparison || stamp(event.submitted_candidate) ? '#' + index : '') : index;
    const title = join(group.name, [...arms].join(' / '));
    button.append(swatch, el('span', title, 'candidateName'));
    const checks = group.paths.filter(path => path.ok != null);
    const ok = group.row ? group.row.ok : checks.length ? checks.every(p => p.ok) : null;
    if (ok != null) button.append(el('span', ok ? '通过' : '未通过', statusClass(ok)));
    if (list(event.submissions).some(s => s.candidate === index)) button.append(el('strong', '已提交'));
    button.title = '显示或隐藏：' + title;
    button.setAttribute('aria-pressed', 'true');
    button.onclick = () => {
      group.visible = !group.visible;
      updateCandidates();
    };
    group.key = button;
    keys.append(button);
  }
}
function updateCandidates() {
  for (const group of candidates.values()) {
    group.key.setAttribute('aria-pressed', String(group.visible));
    group.detail?.setAttribute('aria-pressed', String(group.visible));
  }
  repaint();
}
function collisionText(hit) {
  const xyz = point(hit.xyz_mm) ? hit.xyz_mm.map(number).join(' / ') + ' mm' : '未记录坐标';
  return join('碰撞', hit.kind, xyz);
}
function eventHit(event) {
  // Comparison summaries repeat the first candidate's collision. It must
  // disappear along with that candidate, not remain as a second red cross.
  const hit = event?.collision;
  if (point(hit?.xyz_mm)) {
    for (const group of candidates.values()) {
      const p = group.row?.collision?.xyz_mm;
      if (point(p) && hit.xyz_mm.every((n, i) => n === p[i])) return null;
    }
  }
  return hit;
}
function surfaceDetail(parent, grasp) {
  const load = grasp?.payload;
  if (!load) return;
  const causes = { sparse_surface: '表面点稀少', missing_pad_support: '指垫证据不足',
    insufficient_topology: '连通性不确定', ambiguous_components: '无法确认单一连通面',
    uncertain_extent: '边界不确定', fragmented_surface: '局部表面破碎', surrounding_surface: '下方有环绕表面' };
  const hint = stamp(load.samples) && load.mode === 'tracked' ? '可见负载 ' + load.samples + ' 点' : '未跟踪负载';
  const cells = list(load.pad_cells);
  parent.append(el('span', join(hint, Object.hasOwn(causes, load.reason) && causes[load.reason],
    cells.length === 2 && cells.every(stamp) && '指垫区 −Y/+Y ' + cells.join('/') + ' 格'), 'meta'));
}
function candidateDetail(group) {
  const { row, paths } = group;
  const line = el('button', '', 'evaluation'), key = el('i', '', 'key');
  key.style.color = group.color;
  const heading = el('span');
  const names = new Set(paths.map(p => p.label).filter(name => name && name !== group.name));
  const namesText = [...names].join(' / ');
  heading.append(key, el('strong', namesText.includes(group.name) ? namesText : join(group.name, namesText)));
  if (row) {
    const result = join(outcome(row.ok), row.code, armName(row.failed_arm || row.arm), term(row.failed_stage),
                        stamp(row.failed_index) && `第 ${row.failed_index + 1} 步`);
    heading.append('　', el('span', result, statusClass(row.ok)));
  }
  line.append(heading);
  if (group.pose) line.append(el('span', '请求 · ' + poseSummary(group.pose), 'meta'));
  surfaceDetail(line, row?.grasp);
  if (row?.collision) line.append(el('span', collisionText(row.collision), 'bad'));
  if (row?.message) line.append(el('span', row.message));
  if (paths.length) {
    const text = paths.map(p => join(armName(p.arm), p.kind === 'request' ? '请求' : '预检', p.xyz_mm.length + ' 点'));
    line.append(el('span', text.join('，'), 'meta'));
  }
  line.title = '单独查看此候选，再次点击恢复全部';
  line.setAttribute('aria-pressed', 'true');
  line.onclick = () => {
    const solo = group.visible && [...candidates.values()].every(g => g === group || !g.visible);
    for (const g of candidates.values()) g.visible = solo || g === group;
    updateCandidates();
  };
  group.detail = line;
  detail.append(line);
  posePicker(group);
}
function showPhoto(exposure, id, event) {
  play(false);
  const dialog = $('#photo'), canvas = dialog.querySelector('canvas');
  const ctx = canvas.getContext('2d'), image = new Image();
  const params = event.request || {};
  const uv = params.target_uv || [params.u, params.v];
  const valid = p => list(p).length === 2 && p.every(stamp);
  const roi = list(params.roi);
  const overlay = roi.length === 2 && roi.every(valid) ? 'ROI ' + roi.join(' – ') :
    valid(uv) ? '像素 ' + uv.join(', ') : '';
  const subtitle = dialog.querySelector('span');
  subtitle.textContent = '载入中…';
  ctx.clearRect(0, 0, 640, 480);
  dialog.showModal();
  dialog.onclose = () => { image.onload = image.onerror = null; };
  image.onerror = () => { subtitle.textContent = '观测照片读取失败'; };
  image.onload = () => {
    subtitle.textContent = join('#' + exposure.number, overlay);
    ctx.drawImage(image, 0, 0);
    if (!overlay) return;
    ctx.beginPath();
    if (roi.length === 2 && roi.every(valid)) {
      const [[x,y],[u,v]] = roi;
      ctx.rect(x, y, u-x+1, v-y+1);
    } else {
      const x = uv[0]+.5, y = uv[1]+.5;
      ctx.arc(x,y,9,0,2*Math.PI);
      ctx.moveTo(x-15,y); ctx.lineTo(x+15,y); ctx.moveTo(x,y-15); ctx.lineTo(x,y+15);
    }
    ctx.lineWidth = 3; ctx.strokeStyle = '#09213d'; ctx.stroke();
    ctx.lineWidth = 1.5; ctx.strokeStyle = '#60ffca'; ctx.stroke();
  };
  const url = source.photo(exposure.number, id);
  if (url) image.src = url;
  else image.onerror();
}
$('#photo button').onclick = () => $('#photo').close();
function showLinks(event) {
  const links = el('div', '', 'attachments');
  const go = (number, title) => {
    if (!stamp(number)) return;
    const index = take.events.findIndex(row => row.number === number);
    if (index < 0) return;
    const button = el('button', title);
    button.onclick = () => goEvent(index);
    links.append(button);
  };
  go(event.compared_event, '对照候选 #' + event.submitted_candidate);
  for (const link of list(event.submissions)) go(link.event, '查看提交 #' + link.candidate);
  const capture = event.snapshots ? event : take.events.find(row => row.number === event.observation);
  const id = event.request?.cam_id || 'head_overview';
  if (capture && list(capture.snapshots).includes(id)) {
    const annotated = event.request?.roi || event.request?.target_uv || stamp(event.request?.u);
    const button = el('button', annotated ? '查看观测选点' : '查看观测原图');
    button.onclick = () => showPhoto(capture, id, event);
    links.append(button);
  }
  if ((event.paths.length || [...candidates.values()].some(g => g.pose)) && capture && projectionCameras(capture).length) {
    const button = el('button', '查看路径投影');
    button.onclick = () => showProjection(capture, event);
    links.append(button);
  }
  if (links.childElementCount) detail.append(links);
}
let inspection, measurement, showOptics = true, shownCloud, pinnedCloud, loadCheck, localFit = false;
let pickupChecks = [];
function jumpCloud(frame) {
  play(false);
  if (!layers.cloud) $('#layers [data-layer=cloud]').click();
  renderTime(frame.t_ms, true, selected, take.clouds.indexOf(frame));
}
function markExposure() {
  const pick = pickupChecks.find(v => v.frame.index === shownCloud);
  if (pick && pick !== loadCheck) {
    loadCheck = pick;
    showViewpoints();
    detail.querySelector('.loadSummary')?.replaceWith(loadDetail(pick));
  }
  const picker = $('#pickupSelect');
  if (picker) {
    picker.value = (pick || loadCheck?.raw?.index === shownCloud) ? String(shownCloud) : '';
    const summary = detail.querySelector('.loadSummary');
    if (summary && summary.dataset.mask !== String(Boolean(pick))) {
      summary.replaceWith(loadDetail(loadCheck, Boolean(pick)));
    }
  }
  for (const button of document.querySelectorAll('#viewpoints [data-cloud], .viewStats [data-cloud]')) {
    button.classList.toggle('active', Number(button.dataset.cloud) === shownCloud);
  }
  const fit = $('#loadFit');
  if (fit) {
    const active = stamp(shownCloud) && loadCheck?.frame?.index === shownCloud;
    fit.disabled = !active;
    if (!active) localFit = false;
    fit.setAttribute('aria-pressed',String(localFit));
    $('.loadLegend').hidden = !active;
  }
}
function showViewpoints() {
  const row = $('#viewpoints');
  row.replaceChildren();
  if (loadCheck) {
    row.hidden = !loadCheck.frame && !loadCheck.raw;
    if (!row.hidden) loadControls(row, loadCheck, jumpCloud, enabled => {
      localFit = enabled;
      markExposure();
      fitData();
      resetView();
    }, pickupChecks);
    return;
  }
  row.hidden = !inspection?.wrists.length;
  if (row.hidden) return;
  const toggle = el('button','实拍机位');
  toggle.id = 'optics';
  toggle.disabled = !inspection.wrists.some(v => v.origin);
  toggle.title = '显示或隐藏记录的光心。线框来自标定，虚线不是运动路径';
  toggle.setAttribute('aria-pressed', String(showOptics && !toggle.disabled));
  toggle.onclick = () => {
    showOptics = !showOptics;
    toggle.setAttribute('aria-pressed', String(showOptics));
    fitData();
    repaint(true);
  };
  row.append(toggle);
  const add = (name, frame) => {
    const button = el('button', name);
    button.disabled = !frame;
    button.title = frame ? '查看点云 · '+clock(frame.t_ms) : '缺少对应点云记录';
    if (frame) {
      button.dataset.cloud = frame.index;
      button.onclick = () => jumpCloud(frame);
    }
    row.append(button);
  };
  for (const view of inspection.wrists) add('W'+view.number, view.frame);
  if (inspection.fusion) add('融合', inspection.fusion);
  if (inspection.anchor) row.append(el('span', '虚线指向锚点，非轨迹', 'viewCaption'));
  if (finite(inspection.span) && !inspection.mismatch) row.append(el('span', '光心距 '+number(inspection.span)+' mm'));
}
function showAttachments(event) {
  const links = el('div', '', 'attachments');
  if (stamp(event.number)) {
    for (const { id, name } of cameras) {
      if (!list(event.snapshots).includes(id)) continue;
      const link = el('a', name + ' PNG ↗');
      const url = source.photo(event.number, id);
      if (!url) continue;
      link.href = url;
      link.target = '_blank';
      link.rel = 'noopener noreferrer';
      links.append(link);
    }
    for (const frame of take.clouds) {
      if (frame.event !== event.number) continue;
      const button = el('button', join(frame.source || '点云', clock(frame.t_ms)));
      button.title = '定位到对应点云';
      button.onclick = () => jumpCloud(frame);
      links.append(button);
    }
  }
  if (links.childElementCount) detail.append(links);
  for (const [name, data] of [['请求参数', event.request], ['原始记录', event]]) {
    if (data == null) continue;
    const raw = el('details');
    raw.append(el('summary', name));
    raw.ontoggle = () => {
      if (raw.open && raw.childElementCount === 1) raw.append(el('pre', JSON.stringify(data, null, 2)));
    };
    detail.append(raw);
  }
}
function showDetail(event) {
  detail.replaceChildren();
  detail.scrollTop = 0;
  const execution = $('#execution');
  execution.hidden = !event;
  if (!event) {
    detail.append(el('p', take.events.length ? '选择事件，查看对应路径与执行结果' : '暂无事件详情', 'placeholder'));
    return;
  }
  execution.textContent = event.executed === true ? '已实动' : event.executed === false ? '未实动' : '实动未知';
  execution.className = 'pill' + (event.executed === true ? ' good' : '');
  const result = el('p', '', 'result');
  const {duration, gap} = take.schedule.rows[selected];
  const elapsed = duration != null ? duration + ' ms' : '耗时未知';
  result.append(el('strong', join(term(event.action), armName(event.arm))), el('b', event.code || outcome(event.ok), statusClass(event.ok)),
                el('span', elapsed, 'duration'));
  detail.append(result);
  const timing = join(stamp(event.number) && '事件 #' + event.number,
                      clock(event.t_ms) + (duration != null ? ' – ' + clock(event.end_ms) : ''),
                      finite(event.planning_ms) && '规划 ' + number(event.planning_ms) + ' ms');
  detail.append(el('p', timing, 'meta'));
  if (gap >= 200) detail.append(el('p', '上个请求结束后间隔 ' + clock(gap) + '（未记录新请求）', 'meta'));
  showLinks(event);
  surfaceDetail(detail, event.grasp);
  const failure = join(term(event.failure_phase), armName(event.failed_arm), term(event.failed_stage),
                       stamp(event.failed_index) && `第 ${event.failed_index + 1} 步`);
  if (failure) detail.append(el('p', '失败阶段：' + failure, 'bad'));
  if (event.message && event.message !== 'OK') detail.append(el('p', event.message));
  if (inspection) detail.append(inspectionDetail(inspection, frame => {
    if (frame === inspection.fusion && !showOptics) $('#optics')?.click();
    jumpCloud(frame);
  }));
  if (loadCheck) detail.append(loadDetail(loadCheck, loadCheck.frame?.index === shownCloud));
  if (measurement) detail.append(measurementDetail(measurement));
  const hit = eventHit(event);
  if (hit) detail.append(el('p', collisionText(hit), 'bad'));
  for (const group of candidates.values()) candidateDetail(group);
  const steps = list(event.steps);
  if (steps.length) {
    const ol = el('ol');
    const samples = take.samples.slice(indexAt(take.samples, event.t_ms - 1) + 1, indexAt(take.samples, event.end_ms) + 1);
    for (const [i, step] of steps.entries()) {
      if (!step) continue;
      const item = el('li');
      item.dataset.step = i;
      const sample = samples.find(s => s.step === i && s.stage === step.stage && s.arm === step.arm);
      const name = join(armName(step.arm), term(step.stage));
      if (sample) {
        const jump = el('button', name + '  ' + clock(sample.t_ms), 'stageJump');
        jump.title = '跳到首个实测采样';
        jump.dataset.step = i;
        jump.onclick = () => { play(false); renderTime(sample.t_ms, true, selected); };
        item.append(jump);
      } else item.append(name);
      const ok = step.ok ?? (step.code ? step.code === 'OK' : null);
      item.append('　', el('span', join(step.code, step.message, finite(step.elapsed_ms) && number(step.elapsed_ms)+' ms'), statusClass(ok)));
      const extra = join(i && finite(step.gap_ms) && step.gap_ms >= 1 && '与上一步间隔 '+number(step.gap_ms)+' ms',
                         finite(step.release_check?.elapsed_ms) && '释放后复核 '+number(step.release_check.elapsed_ms)+' ms');
      if (extra) item.append(el('p', extra, 'meta'));
      ol.append(item);
    }
    detail.append(ol);
  }
  showAttachments(event);
  highlightStep();
}
function highlightStep() {
  const current = take.samples[sampleIndex];
  const event = take.events[selected];
  for (const button of detail.querySelectorAll('.stageJump')) {
    const index = Number(button.dataset.step), step = event?.steps?.[index];
    button.classList.toggle('active', Boolean(current && step && current.step === index &&
      current.stage === step.stage && current.arm === step.arm &&
      current.t_ms >= event.t_ms && current.t_ms <= event.end_ms));
  }
}
function selectEvent(index) {
  if (selected === index) return;
  events.children[selected]?.removeAttribute('aria-current');
  markers.children[selected]?.classList.remove('current');
  selected = index;
  const event = take.events[index];
  if (event) {
    const row = events.children[index];
    row.setAttribute('aria-current', 'true');
    markers.children[index].classList.add('current');
    const rect = row.getBoundingClientRect(), area = events.getBoundingClientRect();
    if (rect.top < area.top || rect.bottom > area.bottom) {
      events.scrollTop += rect.top - area.top - (area.height - rect.height) / 2;
    }
  } else events.scrollTop = 0;
  $('#prev').disabled = index <= 0;
  $('#next').disabled = index + 1 >= take.events.length;
  localFit = false;
  inspection = inspectionReport(event, take.clouds);
  measurement = measurementReport(event, take.events);
  pickupChecks = pickupReports(event, take.clouds);
  loadCheck = loadReport(event, take.clouds) || pickupChecks[0];
  showCandidates(event);
  showViewpoints();
  showDetail(event);
  markExposure();
  fitData();
  repaint(true);
}
function feedback(index) {
  if (sampleIndex === index) return;
  sampleIndex = index;
  const sample = take.samples[index];
  $('#sampleTime').textContent = sample ? clock(sample.t_ms) : '—';
  const stage = join(armName(sample?.arm), term(sample?.stage));
  const missing = index === MISSING_SAMPLE ? '采样中断' : take.samples.length ? '等待首个采样' : '无采样';
  $('#stage').title = $('#stage').textContent = sample ? stage : missing;
  const rows = $('tbody').rows;
  for (const [col, side] of ['left', 'right'].entries()) {
    const arm = sample?.[side];
    const values = [arm?.jaw_mm, ...[0, 1, 2].map(i => arm?.xyz_mm?.[i])];
    values.forEach((value, i) => rows[i].cells[col + 1].textContent = number(value));
    const rpy = rows[4].cells[col + 1];
    rpy.textContent = point(arm?.rpy_deg) ? arm.rpy_deg.map(n => Math.round(n)).join(' / ') : '—';
    rpy.title = point(arm?.rpy_deg) ? arm.rpy_deg.map(number).join(' / ') + ' °' : '';
    const pads = rows[5].cells[col + 1];
    pads.textContent = list(arm?.pad_normal_n).map(number).join(' / ') || '—';
    pads.classList.toggle('good', arm?.bilateral === true);
    pads.title = arm?.bilateral == null ? '无独立接触反馈' : arm.bilateral ? '双侧接触' : '未确认双侧接触';
  }
  highlightStep();
  repaint();
}

// Orthographic view. Cloud, grid and the full sampled TCP traces are a
// separate backing layer: playback normally redraws only the overlay.
const cloudCanvas = $('#cloud'), plot = $('#plot');
const background = cloudCanvas.getContext('2d'), ink = plot.getContext('2d');
const layers = {};
const arms = [['left', '#008879'], ['right', '#7052ca']];
const signals = signalChart($('.feedback'), arms, clock, ms => {
  if (!take) return;
  play(false);
  renderTime(ms, true);
});
const home = { yaw: 1.18, tilt: .54, zoom: 1 };
let view = { ...home }, bounds, cloud = [], cloudEvent, focus = true, shadowDirty = true, pendingDraw = 0;
function include(p) {
  if (!point(p)) return;
  if (!bounds) bounds = { min: p.slice(0, 3), max: p.slice(0, 3) };
  for (let i = 0; i < 3; i++) {
    bounds.min[i] = Math.min(bounds.min[i], p[i]);
    bounds.max[i] = Math.max(bounds.max[i], p[i]);
  }
}
function fitData() {
  bounds = null;
  if (!take) return;
  if (localFit && cloud.length && loadCheck?.frame?.index === shownCloud) {
    for (const q of cloud) include(q.xyz);
    const glyph = jawGlyph(loadCheck.pose);
    if (glyph) [...glyph.tips, glyph.tail].forEach(include);
    return;
  }
  if (measurement) {
    include(measurement.xyz);
    include(measurement.eye);
    include(measurement.lo);
    include(measurement.hi);
  }
  if (showOptics && inspection?.wrists.some(v => v.origin)) {
    for (const v of inspection.wrists) {
      include(v.origin);
      v.frustum?.forEach(include);
    }
    if (stamp(shownCloud) && inspection.fusion?.index === shownCloud) inspection.confirmed.forEach(include);
    const p = inspection.anchor;
    if (p) {
      // Include context around a very small patch and leave room for labels.
      for (const s of [-1,1]) include([p[0]+s*70,p[1]+s*70,p[2]+s*35]);
    } else if (cloudEvent === take.events[selected]?.number) {
      for (const q of cloud) include(q.xyz);
    }
  }
  if (focus && selected >= 0) {
    const event = take.events[selected];
    for (const path of event.paths) path.xyz_mm.forEach(include);
    for (const group of candidates.values()) {
      const glyph = jawGlyph(group.pose);
      if (glyph) [...glyph.tips, glyph.tail].forEach(include);
    }
    for (const row of list(event.evaluations)) include(row?.collision?.xyz_mm);
    include(event.collision?.xyz_mm);
    if (!bounds && event.number === cloudEvent && ['get_pointcloud', 'measure_geometry', 'analyze_region'].includes(event.action)) {
      for (const p of cloud) include(p.xyz);
    }
    if (bounds) return;
  }
  for (const s of take.samples) for (const [arm] of arms) include(s[arm]?.xyz_mm);
  for (const event of take.events) {
    include(event.collision?.xyz_mm);
    for (const row of list(event.evaluations)) include(row?.collision?.xyz_mm);
    for (const path of event.paths) path.xyz_mm.forEach(include);
  }
  for (const p of cloud) include(p.xyz);
}
function matchesCloud(frame, data) {
  if (!Array.isArray(data?.points) || data.points.length !== frame.count || !data.points.every(point)) return false;
  if (!['source','index','event','color','t_ms','count'].every(k => data[k] === frame[k])) return false;
  if (frame.color === 'pickup' || data.pickup_view) {
    const a = frame.pickup_view, b = data.pickup_view;
    if (!a || !b || !['stage','arm','candidate','tcp_mm','shown_matched'].every(
      k => JSON.stringify(a[k]) === JSON.stringify(b[k]))) return false;
    return data.points.every((p,i) => i < a.shown_matched ?
      p[3] === 0 && p[4] === 133 && p[5] === 118 : p[3] === 199 && p[4] === 92 && p[5] === 26);
  }
  const a = frame.inspection_view, b = data.inspection_view;
  if (!a || !b) return !a && !b;
  return ['ordinal','camera','width','height','K','T_world_cam'].every(k =>
    JSON.stringify(a[k]) === JSON.stringify(b[k]));
}
const cloudSlot = mediaSlot(async (index, signal) => {
  const frame = take.clouds[index];
  if (frame.color === 'pickup') {
    const event = take.events.find(e=>e.number === frame.event);
    if (!pickupReports(event,take.clouds).some(r=>r.frame === frame)) throw new Error('初抓点云与候选不符');
  }
  const data = await source.cloud(frame.index, signal);
  if (!matchesCloud(frame,data)) throw new Error('点云与录制索引不符');
  return data.points.map(p => {
    const rgb = [3, 4, 5].map(i => finite(p[i]) ? clamp(p[i], 0, 255) : 144);
    return { xyz: p, color: `rgb(${rgb.join(',')})` };
  });
}, (data, index) => {
  cloud = data;
  const frame = take.clouds[index];
  cloudEvent = frame.event;
  shownCloud = frame.index;
  markExposure();
  const info = $('#cloudInfo');
  const mode = {rgb: '原色', height: '高度色', mixed: '原色+高度色', registration: '采样归属', pickup: '预检划分'}[frame.color];
  info.textContent = join(cloud.length.toLocaleString('zh-CN') + ' 点', stamp(frame.event) && '#' + frame.event, mode, frame.source);
  info.title = join(info.textContent, clock(frame.t_ms));
  info.classList.remove('bad');
  source.ply($('#ply'), frame.index, data);
  $('#ply').hidden = !cloud.length;
  fitData();
  repaint(true);
}, (text, error) => {
  cloud = [];
  cloudEvent = undefined;
  shownCloud = undefined;
  const refit = localFit;
  markExposure();
  if (refit) fitData();
  $('#ply').hidden = true;
  $('#ply').removeAttribute('href');
  $('#ply').onclick = null;
  const info = $('#cloudInfo');
  info.textContent = info.title = text || (!layers.cloud ? '点云已隐藏' : take?.clouds.length ? '等待首帧' : '无点云');
  info.classList.toggle('bad', !!error);
  repaint(true);
});
function repaint(back = false) {
  shadowDirty ||= back;
  if (!pendingDraw) pendingDraw = requestAnimationFrame(draw);
}
function projection(w, h) {
  const min = bounds?.min || [-300,-300,0], max = bounds?.max || [300,300,300];
  const [cx, cy, cz] = min.map((n, i) => (n + max[i]) / 2);
  const [dx, dy, dz] = min.map((n, i) => Math.max(50, max[i] - n));
  const a = Math.cos(view.yaw), b = Math.sin(view.yaw), c = Math.cos(view.tilt), s = Math.sin(view.tilt);
  const scale = view.zoom * .83 * Math.min(w / (Math.abs(a)*dx + Math.abs(b)*dy),
    h / (Math.abs(b*s)*dx + Math.abs(a*s)*dy + c*dz));
  function project([x, y, z]) {
    x -= cx; y -= cy; z -= cz;
    const depth = x*b + y*a;
    return [w/2 + (x*a - y*b)*scale, h/2 - (depth*s + z*c)*scale, depth*c - z*s];
  }
  const axes = [[a,-b*s], [-b,-a*s], [0,-c]];
  const pitch = Math.pow(10, Math.floor(Math.log10(Math.max(dx, dy) / 4)));
  const step = [1, 2, 5, 10].find(k => k*pitch >= Math.max(dx, dy)/10) * pitch;
  return { project, cx, cy, z: min[2], step, scale, axes };
}
function segment(ctx, start, end) {
  ctx.moveTo(start[0], start[1]);
  ctx.lineTo(end[0], end[1]);
}
function drawBase(w, h, { project, cx, cy, z, step, axes }) {
  const ctx = background;
  ctx.clearRect(0, 0, w, h);
  ctx.beginPath();
  ctx.strokeStyle = '#dfe8f0';
  ctx.lineWidth = .85;
  for (let i = -6; i <= 6; i++) {
    const x = cx + i*step, y = cy + i*step;
    segment(ctx, project([x,cy-6*step,z]), project([x,cy+6*step,z]));
    segment(ctx, project([cx-6*step,y,z]), project([cx+6*step,y,z]));
  }
  ctx.stroke();
  if (layers.cloud) {
    const check = stamp(shownCloud) && loadCheck?.frame?.index === shownCloud ? loadCheck : null;
    const dots = [];
    for (const [i,p] of cloud.entries()) {
      if (check && !check.show[Number(i >= check.s.shown_matched)]) continue;
      dots.push({pos: project(p.xyz), color:p.color});
    }
    dots.sort((a,b) => b.pos[2] - a.pos[2]);
    const size = clamp(2 * Math.sqrt(view.zoom), 1.5, 5);
    for (const { pos, color } of dots) {
      ctx.fillStyle = color;
      ctx.fillRect(pos[0]-size/2, pos[1]-size/2, size, size);
    }
  }
  ctx.font = 'bold 11px Consolas, monospace';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  axes.forEach(([x,y], i) => {
    ctx.beginPath();
    ctx.lineWidth = 2;
    ctx.fillStyle = ctx.strokeStyle = ['#cf4653', '#008879', '#2b6bce'][i];
    segment(ctx, [39,h-36], [39+x*20,h-36+y*20]);
    ctx.stroke();
    ctx.fillText('XYZ'[i], 39+x*29, h-36+y*29);
  });
  ctx.fillStyle = '#61788f';
  ctx.textAlign = 'left';
  ctx.font = '11px Consolas, monospace';
  ctx.fillText(step + ' mm / 格', 12, 16);
  ctx.fillText(Math.round(view.zoom*100) + '%', w-48, 16);
  ctx.globalAlpha = .36;
  for (const [side, color] of arms) {
    if (layers[side]) trace(ctx, project, side, color, 0, take.samples.length - 1, 1.8);
  }
  ctx.globalAlpha = 1;
}
function trace(ctx, project, side, color, start, end, width) {
  let last, prior;
  ctx.beginPath();
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.lineJoin = ctx.lineCap = 'round';
  for (let i = start; i <= end; i++) {
    const sample = take.samples[i], p = sample[side]?.xyz_mm;
    const pixel = point(p) && project(p);
    if (!pixel) { last = null; continue; }
    if (sample.t_ms - prior > SAMPLE_GAP_MS) last = null;
    prior = sample.t_ms;
    const [x, y] = pixel;
    if (!last) ctx.moveTo(x, y);
    else if (Math.abs(x-last[0]) + Math.abs(y-last[1]) > .4 || i === end) ctx.lineTo(x, y);
    else continue;
    last = [x, y];
  }
  ctx.stroke();
}
function curve(ctx, project, path, color, visible = layers) {
  if (!visible[path.kind] || !path.xyz_mm.length) return;
  const points = path.xyz_mm.map(project);
  const request = path.kind === 'request';
  ctx.strokeStyle = color;
  ctx.lineWidth = request ? 1.3 : 2.6;
  ctx.setLineDash(request ? [] : [6,4]);
  ctx.beginPath();
  ctx.globalAlpha = request ? .46 : 1;
  let started = false;
  for (const p of points) {
    if (!p) { started = false; continue; }
    if (started) ctx.lineTo(...p); else ctx.moveTo(...p);
    started = true;
  }
  // On RGB the only solid line is measured motion. Never present a
  // requested chord through an obstacle as the path that was executed.
  if (!request || visible.connectRequests !== false) ctx.stroke();
  ctx.globalAlpha = 1;
  ctx.setLineDash([]);
  if (!request && points.length > 1) return;
  ctx.lineWidth = 2;
  ctx.fillStyle = 'white';
  for (const p of points) {
    if (!p) continue;
    const [x,y] = p;
    ctx.beginPath();
    ctx.moveTo(x,y-4); ctx.lineTo(x+4,y); ctx.lineTo(x,y+4); ctx.lineTo(x-4,y);
    ctx.closePath();
    ctx.fill(); ctx.stroke();
  }
}
function failure(ctx, project, xyz, tag = '', visible = layers) {
  if (!visible.collision || !point(xyz)) return;
  const pixel = project(xyz);
  if (!pixel) return;
  const [x, y] = pixel;
  ctx.beginPath();
  segment(ctx, [x-5,y-5], [x+5,y+5]);
  segment(ctx, [x-5,y+5], [x+5,y-5]);
  ctx.strokeStyle = 'white'; ctx.lineWidth = 6; ctx.stroke();
  ctx.strokeStyle = '#d61e40'; ctx.lineWidth = 3; ctx.stroke();
  if (tag) {
    ctx.font = 'bold 12px Consolas, monospace';
    ctx.strokeStyle = 'white'; ctx.strokeText(tag, x+8, y-6);
    ctx.fillStyle = '#b51031'; ctx.fillText(tag, x+8, y-6);
  }
}
function draw() {
  pendingDraw = 0;
  const w = plot.clientWidth, h = plot.clientHeight;
  if (!take || !w || !h) return;
  const ratio = Math.min(window.devicePixelRatio || 1, 2);
  for (const ctx of [background, ink]) {
    if (ctx.canvas.width !== Math.round(w*ratio) || ctx.canvas.height !== Math.round(h*ratio)) {
      ctx.canvas.width = Math.round(w*ratio);
      ctx.canvas.height = Math.round(h*ratio);
      ctx.setTransform(ratio,0,0,ratio,0,0);
      shadowDirty = true;
    }
  }
  const camera = projection(w, h), { project } = camera;
  if (shadowDirty) drawBase(w, h, camera);
  shadowDirty = false;
  ink.clearRect(0, 0, w, h);
  ink.lineJoin = ink.lineCap = 'round';
  const event = take.events[selected];
  const start = event ? indexAt(take.samples, event.t_ms-1)+1 : 0;
  const end = stamp(event?.end_ms) ? indexAt(take.samples, event.end_ms) : sampleIndex;
  for (const [side, color] of arms) {
    if (layers[side]) trace(ink, project, side, color, start, end, 3);
  }
  for (const group of candidates.values()) {
    if (group.visible) for (const path of group.paths) curve(ink, project, path, group.color);
  }
  let showHint = false;
  const showPickup = layers.preview && loadCheck?.pose && loadCheck.frame.index === shownCloud &&
    loadCheck.s.candidates.some(i => candidates.get(i)?.visible);
  $('#pickupHint').hidden = !showPickup;
  if (showPickup) {
    drawJaw(ink, project, loadCheck.pose, '#8b36bd');
    showHint = true;
  }
  for (const group of candidates.values()) {
    if (layers.request && group.visible && group.pose) {
      drawJaw(ink, project, group.pose, group.color);
      showHint = true;
    }
  }
  for (const [side, color] of arms) {
    const sample = take.samples[sampleIndex]?.[side];
    const p = sample?.xyz_mm;
    if (!layers[side] || !point(p)) continue;
    if (measuredJaws && point(sample.rpy_deg)) {
      drawJaw(ink, project, sample, color);
      showHint = true;
    }
    const [x,y] = project(p);
    ink.beginPath(); ink.arc(x,y,5.5,0,Math.PI*2);
    ink.fillStyle = color; ink.fill();
    ink.strokeStyle = 'white'; ink.lineWidth = 2; ink.stroke();
  }
  $('.poseHint').hidden = !showHint;
  const optics = showOptics && inspection?.wrists.some(v => v.origin);
  if (optics) drawInspection(ink, project, inspection, shownCloud);
  if (measurement && layers.cloud && (measurement.xyz || cloudEvent === event.number)) {
    drawMeasurement(ink, project, measurement);
  }
  failure(ink, project, eventHit(event)?.xyz_mm);
  for (const group of candidates.values()) {
    if (group.visible) failure(ink, project, group.row?.collision?.xyz_mm, '#' + group.index);
  }
  $('#plotEmpty').textContent = !bounds ? '暂无空间数据' : !optics && !Object.values(layers).some(Boolean) ? '图层已隐藏' : '';
}
function changeView(yaw, tilt, zoom = 1) {
  view.yaw += yaw;
  view.tilt = clamp(view.tilt + tilt, -1.54, 1.54);
  view.zoom = clamp(view.zoom * zoom, .2, 10);
  repaint(true);
}
function resetView() { view = { ...home }; repaint(true); }
let measuredJaws = false;
$('#jawView').onclick = () => {
  measuredJaws = !measuredJaws;
  $('#jawView').setAttribute('aria-pressed', String(measuredJaws));
  repaint();
};
function syncCloud(jump) {
  const event = take.events[selected];
  let index = pinnedCloud ?? indexAt(take.clouds, position);
  const frame = take.clouds[index];
  if (pinnedCloud == null && event?.action === 'compare_programs' &&
      frame?.color === 'pickup' && frame.event === event.number) {
    // A timestamp cannot select among multiple simultaneous proposals.
    // Only a manual selection or an explicitly labelled keyframe can.
    const raw = pickupChecks.find(r => r.frame === frame)?.raw;
    index = raw ? take.clouds.indexOf(raw) : -1;
  }
  const single = event?.action === 'pixel_to_3d';
  const region = ['get_pointcloud','measure_geometry'].includes(event?.action);
  const partition = ['registration','pickup'].includes(take.clouds[index]?.color);
  const foreign = (region || partition) && (!stamp(event?.number) || event.number !== take.clouds[index]?.event);
  cloudSlot(layers.cloud && !single && !foreign ? index : -1, jump);
  if (single || foreign || pinnedCloud === -1) {
    const info = $('#cloudInfo');
    const label = measurement?.xyz ? '像素 '+measurement.uv.join(', ')+' · Z '+number(measurement.xyz[2])+' mm' :
      single ? '无有效反投影' : foreign && region ? '无对应选区点云' : '本次请求无点云';
    info.textContent = info.title = layers.cloud ? label : '点云已隐藏';
  }
}
for (const button of document.querySelectorAll('#layers button')) {
  const key = button.dataset.layer;
  layers[key] = true;
  button.setAttribute('aria-pressed', 'true');
  button.onclick = () => {
    layers[key] = !layers[key];
    button.setAttribute('aria-pressed', String(layers[key]));
    if (key === 'cloud') syncCloud(true);
    repaint(true);
  };
}
let drag;
plot.onpointerdown = event => {
  if (event.button !== 0) return;
  plot.setPointerCapture(event.pointerId);
  drag = event;
};
plot.onpointermove = event => {
  if (event.pointerId !== drag?.pointerId) return;
  changeView((drag.clientX - event.clientX) * .009, (event.clientY - drag.clientY) * .009);
  drag = event;
};
plot.onlostpointercapture = () => { drag = null; };
plot.addEventListener('wheel', event => {
  event.preventDefault();
  changeView(0, 0, event.deltaY > 0 ? .87 : 1.15);
}, { passive: false });
plot.onkeydown = event => {
  const key = event.key;
  if (key === 'Home') resetView();
  else if (['+', '=','-'].includes(key)) changeView(0, 0, key === '-' ? .8 : 1.25);
  else if (key.startsWith('Arrow')) changeView(key === 'ArrowLeft' ? .1 : key === 'ArrowRight' ? -.1 : 0,
                                               key === 'ArrowDown' ? .1 : key === 'ArrowUp' ? -.1 : 0);
  else return;
  event.preventDefault();
};
$('#zoomIn').onclick = () => changeView(0, 0, 1.25);
$('#zoomOut').onclick = () => changeView(0, 0, .8);
$('#resetView').onclick = () => { fitData(); resetView(); };
$('#focus').onclick = () => {
  focus = !focus;
  $('#focus').setAttribute('aria-pressed', String(focus));
  fitData();
  resetView();
};
function expandPlot(large) {
  $('.space').classList.toggle('enlarged', large);
  $('#fullPlot use').setAttribute('href', large ? '#collapse' : '#expand');
  label($('#fullPlot'), large ? '恢复布局（Esc）' : '放大空间视图');
}
$('#fullPlot').onclick = plot.ondblclick = () => expandPlot(!$('.space').classList.contains('enlarged'));
new ResizeObserver(() => repaint(true)).observe(plot);

// Transport uses a monotonic clock, never the nominal frame rate of an AVI.
let playFrame, origin, from;
function renderTime(ms, jump = false, preferred, cloudIndex) {
  pinnedCloud = cloudIndex;
  position = clamp(Math.floor(ms), 0, take.duration_ms);
  seek.value = position;
  seek.style.setProperty('--progress', (take.duration_ms ? position/take.duration_ms*100 : 0) + '%');
  $('#now').textContent = clock(position);
  for (const { id, frame, syncLag } of cameras) {
    frame(indexAt(take.cameras[id], position), jump);
    syncLag();
  }
  const sample = indexAt(take.samples, position);
  const stale = sample >= 0 && position - take.samples[sample].t_ms > SAMPLE_GAP_MS;
  feedback(stale ? MISSING_SAMPLE : sample);
  signals(take, position, sampleIndex);
  let index = indexAt(take.events, position);
  // Simultaneous requests remain independently selectable.
  if (!jump && selected >= 0 && take.events[index]?.t_ms === take.events[selected].t_ms) index = selected;
  selectEvent(preferred ?? index);
  syncCloud(jump);
}
function play(on) {
  cancelAnimationFrame(playFrame);
  playing = on;
  const button = $('#play');
  button.setAttribute('aria-label', on ? '暂停' : '播放');
  button.title = (on ? '暂停' : '播放') + '（空格）';
  button.querySelector('use').setAttribute('href', on ? '#pauseIcon' : '#playIcon');
  if (!on) return;
  if (position >= take.duration_ms) renderTime(0, true);
  from = position;
  origin = performance.now();
  playFrame = requestAnimationFrame(tick);
}
function tick(now) {
  renderTime(from + Math.max(0, now - origin) * Number($('#speed').value));
  if (position >= take.duration_ms) play(false);
  else playFrame = requestAnimationFrame(tick);
}
function goEvent(index) {
  if (!take?.events[index]) return;
  play(false);
  const row = take.events[index];
  const first = loadReport(row, take.clouds)?.frame ||
    (stamp(row.number) && take.clouds.find(c => c.event === row.number && c.t_ms >= row.t_ms &&
      c.color !== 'pickup' &&
      (!stamp(row.end_ms) || c.t_ms <= row.end_ms)));
  // A click on a measurement should show its own samples, not a stale
  // cloud from the previous request. Keep camera clocks synchronized.
  renderTime(first?.t_ms ?? row.t_ms, true, index, first ? take.clouds.indexOf(first) : -1);
}
function ticks() {
  if (!take) return;
  const bar = $('#ticks'), total = take.duration_ms;
  bar.replaceChildren();
  if (!total) return;
  const count = clamp(Math.floor(bar.clientWidth / 65), 2, 12);
  const unit = 10 ** Math.floor(Math.log10(total / count));
  const step = Math.max(1, unit * [1, 2, 5, 10].find(k => unit * k >= total / count));
  for (let ms = 0; ms <= total; ms += step) {
    const tick = el('span', step < 1000 ? (ms / 1000) + 's' : clock(ms, false));
    tick.style.left = (ms / total * 100) + '%';
    if (ms / total > .96) tick.style.transform = 'translateX(-90%)';
    bar.append(tick);
  }
}
new ResizeObserver(ticks).observe($('#ticks'));
$('#play').onclick = () => play(!playing);
$('#prev').onclick = () => goEvent(selected - 1);
$('#next').onclick = () => goEvent(selected + 1);
$('#speed').onchange = () => { if (playing) play(true); };
seek.oninput = () => { play(false); renderTime(Number(seek.value), true); };
document.addEventListener('keydown', event => {
  if (!take || $('dialog[open]') || event.altKey || event.metaKey || event.ctrlKey) return;
  if (event.key === 'Escape') { enlarge(null); expandPlot(false); }
  if (event.code === 'Space' && !event.target.closest('button,select,summary')) {
    event.preventDefault();
    if (!event.repeat && !$('#play').disabled) play(!playing);
  }
});
document.addEventListener('visibilitychange', () => { if (document.hidden) play(false); });
installStory();
$('#timingOpen').onclick = showTiming;
$('#timingClose').onclick = () => $('#timing').close();

function normalize(data, id) {
  if (data?.id !== id || !stamp(data.duration_ms)) throw new Error('录制索引无效');
  const timed = rows => list(rows).filter(row => stamp(row?.t_ms)).sort((a,b) => a.t_ms - b.t_ms);
  const camerasById = {};
  for (const { id } of cameras) {
    const times = list(data.cameras?.[id]);
    // Never renumber frames by filtering out a timestamp or sorting in place.
    camerasById[id] = times.every((t,i) => stamp(t) && (!i || t >= times[i-1])) ? times : [];
  }
  const events = timed(data.events);
  for (const event of events) {
    event.paths = list(event.paths).filter(p => p?.kind === 'request' || p?.kind === 'preview').map(p => ({
      ...p, label: String(p.label ?? '路径'), xyz_mm: list(p.xyz_mm).filter(point),
    }));
  }
  const schedule = requestSchedule({...data, events});
  const record = { ...data, cameras: camerasById, events, schedule, samples: timed(data.samples),
                   clouds: timed(data.clouds).filter(frame => stamp(frame.index)) };
  record.moments = reviewMoments(record);
  return record;
}
function reset(title) {
  session?.abort();
  session = new AbortController();
  play(false);
  take = source = null;
  measurement = loadCheck = inspection = shownCloud = pinnedCloud = undefined;
  pickupChecks = [];
  localFit = false;
  showOptics = true;
  signals(null, 0, -1);
  selected = sampleIndex = -2;
  position = 0;
  enlarge(null);
  expandPlot(false);
  for (const camera of cameras) camera.frame(-1, true);
  cloudSlot(-1, true);
  candidates.clear();
  $('#summary').textContent = '';
  notice();
  empty(title);
  return session.signal;
}
async function openTake(id) {
  const signal = reset('正在读取录制…');
  if (!replaySource.local) {
    const url = new URL(location.href);
    url.searchParams.set('id', id);
    history.replaceState(null, '', url);
  }
  try {
    source = replaySource.open(id, signal);
    const data = await source.manifest();
    if (signal.aborted) return;
    take = normalize(data, id);
    $('#empty').hidden = true;
    $('main').hidden = false;
    const size = finite(take.bytes) && (take.bytes / 1048576).toFixed(1) + ' MiB';
    const summary = join(take.samples.length + ' 次采样', take.clouds.length + ' 帧点云', size,
                         take.dropped && '丢弃 ' + take.dropped + ' 项');
    $('#summary').textContent = $('#summary').title = summary;
    const noData = !take.events.length && !take.samples.length && !take.clouds.length &&
                   cameras.every(({ id }) => !take.cameras[id].length);
    notice(join(take.error || (take.status === 'error' && '录制异常，部分数据可能缺失'),
                noData && '本次录制没有可回放的数据'));
    for (const button of document.querySelectorAll('#layers button')) {
      layers[button.dataset.layer] = true;
      button.setAttribute('aria-pressed', 'true');
    }
    seek.max = Math.max(1, take.duration_ms);
    seek.disabled = $('#play').disabled = !take.duration_ms || noData;
    $('#duration').textContent = clock(take.duration_ms);
    enableDownloads(false);
    fitData();
    resetView();
    buildEvents();
    buildMoments();
    ticks();
    renderTime(0, true);
  } catch (err) {
    if (!signal.aborted) {
      take = null;
      empty('无法打开这段录制', err.message + '。可切换其他录制，或刷新后重试。');
    }
  }
}
async function refresh(files) {
  const signal = reset('正在读取录制列表…');
  const requested = !replaySource.local && new URL(location.href).searchParams.get('id');
  picker.disabled = true;
  picker.replaceChildren(new Option('读取中…', ''));
  try {
    const data = await replaySource.catalogue(signal, files);
    if (signal.aborted) return;
    if (!Array.isArray(data?.recordings)) throw new Error('录制列表格式异常');
    const records = data.recordings.filter(r => typeof r?.id === 'string' && /^[\w-]+$/.test(r.id) &&
                                           !['start','stop','status'].includes(r.id) && stamp(r.duration_ms));
    picker.replaceChildren();
    for (const r of records) {
      const status = r.status === 'error' ? '异常' : r.status === 'limited' ? '已达上限' : '';
      const option = new Option(join(dateTime(r.started_at), clock(r.duration_ms, false), status, r.id.slice(0, 8)), r.id);
      option.title = join(r.id, r.error);
      picker.append(option);
    }
    const active = data.active;
    if (active) {
      const current = new Option(join('录制中', dateTime(active.started_at), '结束后刷新'), '');
      current.disabled = true;
      picker.append(current);
    }
    if (!records.length) {
      if (!active) picker.append(new Option('暂无历史录制', ''));
      if (replaySource.local) empty('未找到已保存的录像', '请选择含 summary.json 和 manifest.json 的录像文件夹，或其上级目录。');
      else empty(active ? '正在录制' : '暂无历史录制', active ? '录制结束后，点击右上角刷新。' : '在控制面板完成录制后，可在这里回放。');
      return;
    }
    picker.disabled = false;
    if (requested && !records.some(r => r.id === requested)) {
      const waiting = requested === active?.id;
      const missing = new Option('请选择历史录制', '', true, true);
      missing.disabled = true;
      picker.prepend(missing);
      picker.value = '';
      empty(waiting ? '这段录制尚未结束' : '找不到指定录制', '请选择其他历史录制，或稍后刷新。');
      return;
    }
    picker.value = requested || records[0].id;
    openTake(picker.value);
  } catch (err) {
    if (!signal.aborted) {
      picker.replaceChildren(new Option('读取失败', ''));
      empty('无法读取历史录制', err.message + '。请点击右上角刷新重试。');
    }
  }
}
picker.onchange = () => { if (picker.value) openTake(picker.value); };
if (replaySource.local) {
  const input = $('#folder'), open = $('#refresh');
  $('h1 span').textContent = '离线回放';
  open.classList.add('local');
  open.textContent = '选目录';
  label(open, '选择录像文件夹');
  $('#browse').hidden = false;
  open.onclick = $('#browse').onclick = () => { play(false); input.click(); };
  input.onchange = () => {
    const files = Array.from(input.files);
    input.value = '';
    if (files.length) refresh(files);
  };
  picker.replaceChildren(new Option('尚未选择目录', ''));
  empty('离线查看任务录像', '选择 logs/recordings 或其中一段录像的文件夹。仅在本机读取，不上传，不连接仿真。');
} else {
  $('#refresh').onclick = () => refresh();
  refresh();
}
