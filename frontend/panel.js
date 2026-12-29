'use strict';

const $ = selector => document.querySelector(selector);
const $$ = selector => document.querySelectorAll(selector);
// Keep the original shortcut cycle independent of catalogue order and additions.
const classicScenes = {
  single_pick_place: '单臂抓放', bimanual_handover: '双臂交接',
  gso_semantic_sorting: '家居分拣', gso_bimanual_handover: '实物交接',
};
const environments = { kitchen: '厨房', pantry: '餐边柜', workshop: '工坊' };
const sceneSelect = $('#sceneSelect');
const switchScene = $('#switch');
let scenes = {};
let extendedScenes = [];
let retryScenesAt = 0;
const errors = {
  BUSY: '设备忙，未执行', ESTOP_ACTIVE: '急停锁定',
};
const step = $('#step');
const jaw = $('#jaw');
const stopButton = $('#estop');
let arm = 'left';
let angle = 5;
let state;
let editingJaw = false;
let pending = null;
let revision = 0;
let polling;
let lastCommand = '';
let failedRequest = '';

function text(node, value) {
  if (node.textContent !== value) node.textContent = value;
}

function select(key, value) {
  for (const button of $$(`[data-${key}]`)) {
    button.setAttribute('aria-pressed', button.dataset[key] === String(value));
  }
}

// Native MJPEG decoding: no JS frame queues. Release all render subscriptions when hidden.
const cameras = [
  ['head_overview', '头部全局视角'], ['table_side', '台面外部视角'],
  ['left_wrist', '左腕·夹爪第一视角', 'left'], ['right_wrist', '右腕·夹爪第一视角', 'right'],
].map(([id, name, wrist], index) => {
  const card = $('#camera').content.firstElementChild.cloneNode(true);
  card.querySelector('b').textContent = `0${index + 1}`;
  card.querySelector('strong').textContent = name;
  if (!wrist) card.querySelector('.feed').append($('#triad').content.cloneNode(true));
  $('#cameras').append(card);
  const image = card.querySelector('img');
  const placeholder = card.querySelector('.placeholder');
  const rate = card.querySelector('.rate');
  rate.title = '服务端活跃相机平均帧率';
  let retry;
  function connect() {
    clearTimeout(retry);
    if (document.hidden) {
      card.classList.remove('live');
      image.removeAttribute('src');
      return;
    }
    placeholder.textContent = '连接视频中…';
    image.src = `/api/stream/${id}`;
  }
  image.onload = () => {
    if (!card.classList.contains('live')) card.classList.add('live');
  };
  image.onerror = () => {
    card.classList.remove('live');
    placeholder.textContent = '视频中断 · 正在重连';
    if (!document.hidden) retry = setTimeout(connect, 2000);
  };
  document.addEventListener('visibilitychange', connect);
  connect();
  return { id, card, wrist, rate, connect, triad: card.querySelector('.triad') };
});

// Differentiate the pinhole projection at the selected TCP. Principal point and
// square-pixel focal length cancel in the direction of the projected displacement.
function drawAxes(svg, view, tcp) {
  svg.style.visibility = view ? 'visible' : 'hidden';
  if (!view) return;
  const relative = tcp.map((x, i) => x - view.origin_mm[i]);
  const dot = v => relative.reduce((sum, x, i) => sum + x * v[i], 0);
  const depth = view.forward ? dot(view.forward) : 1;
  if (depth <= 0) {
    svg.style.visibility = 'hidden';
    return;
  }
  const axes = [...svg.querySelectorAll('g')].map((group, i) => {
    const dz = (view.forward?.[i] ?? 0) / depth;
    const dx = view.right[i] - dot(view.right) * dz;
    const dy = view.down[i] - dot(view.down) * dz;
    const length = Math.hypot(dx, dy);
    const path = group.querySelector('path');
    // An axis parallel to the viewing ray has no 2D direction.
    if (length < 1e-8) {
      path.setAttribute('d', 'M24 0a5 5 0 1 0 10 0a5 5 0 1 0 -10 0');
      path.removeAttribute('transform');
      return { group, x: 43, y: 0 };
    }
    path.setAttribute('d', 'M0 0H26m-6 -4 6 4 -6 4');
    path.setAttribute('transform', `rotate(${Math.atan2(dy, dx) * 180 / Math.PI})`);
    return { group, x: 39 * dx / length, y: 39 * dy / length };
  });
  // Near a grazing angle two axes can converge. Separate only the labels.
  axes.forEach((a, i) => {
    for (const b of axes.slice(i + 1)) {
      if (Math.abs(a.x - b.x) < 24 && Math.abs(a.y - b.y) < 18) {
        if (Math.abs(a.x) >= Math.abs(a.y)) {
          const mid = (a.y + b.y) / 2, gap = a.y < b.y ? -10 : 10;
          a.y = mid + gap; b.y = mid - gap;
        } else {
          const mid = (a.x + b.x) / 2, gap = a.x < b.x ? -13 : 13;
          a.x = mid + gap; b.x = mid - gap;
        }
      }
    }
    const label = a.group.querySelector('text');
    label.setAttribute('x', a.x);
    label.setAttribute('y', a.y + 5);
  });
}

for (const side of ['left', 'right']) {
  $('#telemetry').insertAdjacentHTML('beforeend', `<div class="reading ${side}">
    <strong>${side.toUpperCase()} <small>mm</small></strong><span class="opening">Jaw <b>—</b> mm</span>
    <span class="x">X <b>—</b></span><span class="y">Y <b>—</b></span><span class="z">Z <b>—</b></span></div>`);
}

for (const mode of ['translate', 'rotate']) {
  const group = mode === 'translate' ? $('#move') : $('#rotate');
  for (const sign of [-1, 1]) {
    for (const axis of ['x', 'y', 'z']) {
      const label = (sign < 0 ? '-' : '+') + axis.toUpperCase();
      const suffix = mode === 'rotate' ? { x: 'roll', y: 'pitch', z: 'yaw' }[axis]
        : axis === 'z' ? (sign < 0 ? 'Down' : 'Up') : '';
      const button = document.createElement('button');
      button.innerHTML = `<span class="axis-label ${axis}">${label}</span> ${suffix}`;
      button.onclick = () => {
        const delta = sign * (mode === 'translate' ? Number(step.value) : angle);
        const unit = mode === 'translate' ? ' mm' : '°';
        send(button, 'step', { arm, mode, axis, delta }, `${armName()} ${label} · ${Math.abs(delta)}${unit}`);
      };
      group.append(button);
    }
  }
}

function armName() { return arm === 'left' ? '左臂' : '右臂'; }
function slider(input, value) {
  input.value = value;
  input.style.setProperty('--fill', `${100 * (value - input.min) / (input.max - input.min)}%`);
  text($(`#${input.id}Value`), `${value} mm`);
}
function distance(value) {
  slider(step, value);
  select('step', value);
  text($('#limit'), value);
  $('meter').value = value;
}
step.oninput = () => distance(step.value);
for (const b of $$('[data-step]')) b.onclick = () => distance(b.dataset.step);
for (const b of $$('[data-angle]')) b.onclick = () => {
  angle = Number(b.dataset.angle);
  select('angle', angle);
};
for (const b of $$('[data-arm]')) b.onclick = () => {
  arm = b.dataset.arm;
  editingJaw = false;
  render();
};
for (const b of $$('[data-mode]')) b.onclick = () => {
  send(b, 'mode', { control_mode: b.dataset.mode }, b.textContent);
};
for (const b of $$('[data-grip]')) b.onclick = () => {
  const action = b.dataset.grip;
  send(b, 'gripper', { arm, action }, `${armName()} · ${action === 'open' ? '张开夹爪' : '闭合夹爪'}`);
};
jaw.oninput = () => {
  editingJaw = true;
  slider(jaw, jaw.value);
};
jaw.onchange = () => {
  const opening_mm = Number(jaw.value);
  editingJaw = false;
  send(jaw, 'gripper', { arm, action: 'set', opening_mm }, `${armName()} · 开度 ${opening_mm} mm`);
};
jaw.onpointercancel = () => { editingJaw = false; render(); };
$('#reset').onclick = event => send(event.currentTarget, 'reset', {}, '回初始位姿');
async function loadScenes(signal) {
  try {
    scenes = await api('scenes', undefined, signal);
  } catch {
    // The classic shortcut remains usable while the catalogue is unavailable.
    if (signal.reason?.name !== 'AbortError') retryScenesAt = Date.now() + 10000;
    return;
  }
  // Lead with the workstations; keep the catalogue order within each environment.
  const groups = new Map();
  const lab = document.createElement('optgroup');
  lab.label = '经典实验室';
  for (const [id, { title, goal, environment }] of Object.entries(scenes)) {
    if (environment && !groups.has(environment)) {
      const group = document.createElement('optgroup');
      group.label = environments[environment] || environment;
      groups.set(environment, group);
    }
    const option = new Option('', id);
    option.label = title;
    option.title = goal;
    (groups.get(environment) || lab).append(option);
  }
  sceneSelect.replaceChildren(...groups.values());
  extendedScenes = Array.from(sceneSelect.options, option => option.value);
  if (lab.childElementCount) sceneSelect.append(lab);
  const names = Array.from(sceneSelect.children, group => group.label);
  sceneSelect.title = `${names.join(' / ')} · 切换将复位双臂和物品`;
  text($('#sceneCount'), `${sceneSelect.options.length} 项`);
}
function nextScene(id) {
  const ids = scenes[id]?.environment ? extendedScenes : Object.keys(classicScenes);
  return ids[(ids.indexOf(id) + 1) % ids.length];
}
function changeScene(control, scene) {
  if (control.disabled || scene === state.scene) return;
  send(control, 'reset', { scene }, '切换场景');
}
sceneSelect.onchange = () => changeScene(sceneSelect, sceneSelect.value);
switchScene.onclick = () => changeScene(switchScene, nextScene(state.scene));
$('#overlay').onclick = event => {
  const hidden = $('#cameras').classList.toggle('hide-axes');
  event.currentTarget.setAttribute('aria-pressed', !hidden);
  text($('#overlay span'), hidden ? '关' : '开');
};
stopButton.onclick = event => {
  // A second click of a double-click must never release a newly latched stop.
  if (event.detail > 1 && state?.estop) return;
  emergency(!(state?.online && state.estop));
};
window.addEventListener('keydown', event => {
  if (event.key !== 'Escape' || event.repeat) return;
  // Let the browser also dismiss an open picker, without swallowing the stop.
  if (!event.composedPath().includes(sceneSelect)) event.preventDefault();
  emergency(true);
});
function emergency(active) {
  if (pending?.stopping || (!active && (pending || state.busy))) return;
  send(stopButton, 'estop', { active }, active ? '急停' : '解除急停');
}

function feedback(message, tone = '') {
  const result = $('#result');
  text(result, message);
  result.dataset.tone = tone;
}
function showResult() {
  if (pending) return feedback(`${pending.label} · 执行中...`);
  if (state?.estop) return feedback('急停已锁定 · 动作禁止', 'error');
  if (failedRequest) return feedback(failedRequest, 'error');
  if (!state) return feedback('正在连接…');
  if (!state.online) return feedback('连接中断 · 控制禁用', 'error');
  if (state.skill) {
    const { arm, stage, index, count } = state.skill;
    const labels = { inspect: '腕部近拍', scan_return: '观察臂回位', fusion: '局部点云融合',
      park: '空闲臂避让', restore: '空闲臂回位', approach: '同步调爪与接近', verify: '视觉复核', planning: '运动预检', move_spline: '样条移动', move_arc: '弧线移动', move_linear: '直线移动', move_pose: '指定位姿',
      move_guarded: '受保护接触', push: '水平推移', press: '下压与回弹', retreat: '安全上退', standby: '移至待机位',
      set: '调整开度', open: '释放', close: '夹持', assert_grasp: '确认夹持', return_home: '安全回位' };
    const percent = state.trajectory ? ` (${Math.round(state.trajectory.progress * 100)}%)` : '';
    return feedback(`${arm === 'left' ? '左臂' : '右臂'} · ${labels[stage] || stage}${count ? ` ${index + 1}/${count}` : ''}${percent}`);
  }
  if (state.trajectory) {
    const { arm, progress } = state.trajectory;
    const side = arm === 'left' ? 'Left' : 'Right';
    return feedback(`轨迹执行中 · ${side} arm (${Math.round(progress * 100)}%)`);
  }
  if (state.busy) return feedback('执行中...');
  const result = state.last_action;
  $('#result').title = `${result.code} · ${result.message}`;
  if (result.code === 'LIMIT_CLAMPED' || !result.ok) {
    const detail = errors[result.code] || `${result.code} · ${result.message}`;
    return feedback(detail, result.ok ? 'warning' : 'error');
  }
  if (state.runtime === 'shadow') return feedback('影子模式 · 仅观测和预检，禁止运动', 'warning');
  if (state.task_success) {
    const kind = scenes[state.scene]?.kind;
    if (kind === 'place' || (!kind && state.scene in classicScenes)) {
      const names = state.objects.filter(o => o.released_in_box).map(o => o.id === 'cube' ? '积木' : o.name);
      return feedback(`${names.join('、') || '物品'}已入盒`, 'ok');
    }
    const messages = { push: '圆盘已在绿色圈内停稳', slide: '滑块已到达绿色端点', press: '蓝色、橙色按钮已依次按下并弹回' };
    return feedback(messages[kind] || '任务已完成', 'ok');
  }
  feedback(state.command_age_s == null ? '就绪 · 等待指令' : `${lastCommand || '上一步'} · 成功`, 'ok');
}
function renderChecks(checks) {
  // A fresh scorecard replaces the previous one. Never latch a past success.
  const list = $('#taskChecks');
  const entries = Object.entries(checks ?? {});
  let count = 0;
  entries.forEach(([label, done], i) => {
    const item = list.children[i] || list.appendChild(document.createElement('li'));
    if (done) count++;
    if (item.textContent === label && item.classList.contains('done') === done) return;
    text(item, label);
    item.classList.toggle('done', done);
    item.setAttribute('aria-label', `${label}：${done ? '已完成' : '未完成'}`);
  });
  while (list.childElementCount > entries.length) list.lastElementChild.remove();
  return entries.length ? `达标 ${count}/${entries.length}` : '任务进度';
}
function renderTask(online, blocked) {
  const id = online ? state.scene : '';
  const scene = scenes[id];
  sceneSelect.disabled = blocked || !scene;
  if (sceneSelect.value !== id) sceneSelect.value = id;
  const next = nextScene(id);
  switchScene.disabled = blocked || next === id;
  switchScene.title = `下一项：${scenes[next]?.title || classicScenes[next]}（${scene?.environment ? '扩展工位' : '经典四项'}循环）· 顶部可选全部任务`;
  text($('#scene'), online ? scene?.title || classicScenes[id] || '未知场景' : '读取场景');
  text($('#objects'), online ? state.objects.map(o => o.name).join('、') : '—');
  text($('#taskGoal'), online ? scene?.goal || '暂无任务说明' : '等待连接…');

  // Only the driver can confirm completion, independently of motion/skill progress.
  const progress = online ? state.task_progress : null;
  const complete = !!(online && state.task_success);
  $('.task').classList.toggle('complete', complete);
  const status = renderChecks(online ? state.task_checks : null);
  text($('#taskStatus'), complete ? '已完成' : status);
  $('#taskProgress').value = progress ?? 0;
  text($('#taskPercent'), progress == null ? '—' : `${Math.round(progress * 100)}%`);
}
function render() {
  const online = state?.online;
  const stopped = online && state.estop;
  const blocked = !online || stopped || state.motion_enabled === false || state.busy || !!pending;
  document.body.classList.toggle('online', !!online);
  document.body.classList.toggle('offline', !!state && !online);
  document.body.classList.toggle('stopped', !!stopped);
  text($('#connection span'), stopped ? '已急停' : online ? '在线' : state ? '离线' : '连接中');
  text($('#estop span'), stopped ? '解除急停' : '急停');
  stopButton.disabled = !!pending?.stopping || !!(stopped && (state.busy || pending));
  for (const button of $$('aside button:not(#overlay), .mode button, input')) button.disabled = blocked;
  select('arm', arm);
  select('mode', state?.control_mode);
  showResult();
  if (blocked) editingJaw = false;
  if (!online) text($('#jawValue'), '— mm');
  if (online && !editingJaw && pending?.button !== jaw) slider(jaw, Number(state[arm].jaw_mm.toFixed(1)));
  renderTask(online, blocked);
  const fps = online ? state.fps.toFixed(1) : '—';
  text($('#fps'), fps);
  text($('#latency'), online ? String(Math.round(state.last_step_ms)) : '—');
  text($('#age'), online && state.command_age_s != null ? `${state.command_age_s.toFixed(1)} s 前` : '');
  for (const { id, card, wrist, rate, triad } of cameras) {
    if (triad) drawAxes(triad, online && state.camera_views?.[id], state?.[arm]?.xyz_mm);
    text(rate, `${card.classList.contains('live') ? fps : '—'} Hz`);
    if (wrist) text(card.querySelector('.wrist'), `Jaw ${online ? state[wrist].jaw_mm.toFixed(1) : '—'} mm`);
  }
  for (const side of ['left', 'right']) {
    const values = online ? [state[side].jaw_mm, ...state[side].xyz_mm] : [];
    $$(`.${side} b`).forEach((node, index) => text(node, online ? values[index].toFixed(1).replace(/^-0[.]0$/, '0.0') : '—'));
  }
}

async function api(path, body, signal = AbortSignal.timeout(6000)) {
  const options = { cache: 'no-store', signal };
  if (body) Object.assign(options, {
    method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body),
  });
  const response = await fetch(`/api/${path}`, options);
  if (!response.ok) throw new Error(`HTTP ${response.status}`);
  return response.json();
}

// Only a stop may preempt an in-flight request. Never replay a POST or apply its stale reply.
async function send(button, path, body, label) {
  const stopping = path === 'estop' && body.active;
  if (state?.runtime === 'shadow' && path !== 'estop') return;
  if (!stopping && (pending || !state?.online || state.busy || (state.estop && path !== 'estop'))) return;
  const token = ++revision;
  // Four HTTP/1.1 streams: release a polling slot for a simultaneous emergency stop.
  polling?.abort();
  pending?.button.classList.remove('pending');
  pending = { button, label, stopping };
  button.classList.remove('confirm', 'reject');
  button.classList.add('pending');
  render();
  let success = false;
  try {
    const reply = await api(path, body);
    if (revision !== token) return;
    state = reply.state;
    success = reply.ok;
    failedRequest = '';
    lastCommand = label;
  } catch {
    if (revision !== token) return;
    state = { online: false };
    failedRequest = `${label} · 结果未确认`;
  } finally {
    if (revision === token) {
      pending = null;
      button.classList.remove('pending');
      const flash = success ? 'confirm' : 'reject';
      button.classList.add(flash);
      setTimeout(() => button.classList.remove(flash), 340);
      render();
    }
  }
}
async function poll() {
  const token = revision;
  try {
    if (pending || document.hidden) return;
    polling = new AbortController();
    const signal = AbortSignal.any([polling.signal, AbortSignal.timeout(2000)]);
    const next = await api('state', undefined, signal);
    if (token !== revision) return;
    if (next.command_age_s < state?.command_age_s || next.last_step_ms !== state?.last_step_ms) lastCommand = '';
    if (state?.online === false && next.online) cameras.forEach(camera => camera.connect());
    state = next;
    if (next.online && !sceneSelect.options.length && Date.now() >= retryScenesAt) {
      // Reuse the abortable polling slot; always leave a connection for ESC.
      render();
      await loadScenes(signal);
    }
  } catch {
    if (token === revision) state = { online: false };
  } finally {
    polling = null;
    setTimeout(poll, (state?.trajectory || state?.skill) ? 100 : 350);
    if (token === revision && !pending && !document.hidden) render();
  }
}
distance(step.value);
select('angle', angle);
render();
poll();
