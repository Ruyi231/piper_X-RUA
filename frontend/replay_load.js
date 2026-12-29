'use strict';

// Pair only this request's original observation and its recorded mask.
// The acquisition clock may be shared; the file index is not a list position.
function loadReport(event, clouds) {
  return partitionReport(event, clouds, event?.load_check, 'registration');
}

function partitionReport(event, clouds, s, color) {
  if (!s || !stamp(event.number) || !stamp(s.t_ms) || s.t_ms < event.t_ms ||
      (stamp(event.end_ms) && s.t_ms > event.end_ms) || !['left','right'].includes(s.arm) ||
      ![s.matched_points,s.static_points,s.shown_matched].every(stamp) ||
      typeof s.matched !== 'boolean' || s.matched !== (s.matched_points > 0) ||
      s.shown_matched > s.matched_points || s.matched !== (s.shown_matched > 0) ||
      (color === 'registration' && typeof s.wrist !== 'boolean')) return null;
  const frames = clouds.filter(f => f.event === event.number && f.t_ms === s.t_ms);
  const masks = frames.filter(f => f.color === color && stamp(s.cloud) && f.index === s.cloud);
  const raw = frames.filter(f => !['registration','pickup'].includes(f.color));
  const frame = masks.length === 1 && stamp(masks[0].count) && masks[0].count >= s.shown_matched &&
    masks[0].count-s.shown_matched <= s.static_points ? masks[0] : null;
  return {s, frame, raw:raw.length === 1 ? raw[0] : null, show:[true,true]};
}

// A first grasp is a proposed partition, never a registration or contact.
// Explicitly bind all reused plans and their measured footprint to this file.
function pickupReports(event, clouds) {
  const records = list(event?.pickup_checks);
  if (!records.length || records.length > 4 || event.load_check || event.preflight !== 'geometry' ||
      !['compare_programs','preview_trajectory','execute_program'].includes(event.action)) return [];
  const batch = event.action === 'compare_programs';
  const used = new Set();
  const reports = [];
  for (const s of records) {
    if (!s || !stamp(s.stage) || !point(s.tcp_mm) || !stamp(s.cloud) || !list(s.candidates).length ||
        s.candidates.length > 4 || s.t_ms !== records[0]?.t_ms) return [];
    const check = partitionReport(event, clouds, s, 'pickup');
    const tag = check?.frame?.pickup_view;
    if (!tag || tag.arm !== s.arm || tag.stage !== s.stage || tag.candidate !== s.candidates[0] ||
        tag.shown_matched !== s.shown_matched || !point(tag.tcp_mm) ||
        !s.tcp_mm.every((v,i) => v === tag.tcp_mm[i]) || check.frame.count > 3000) return [];
    let pose;
    for (const id of s.candidates) {
      if (!stamp(id) || id > 3 || used.has(id) || (!batch && id !== (event.submitted_candidate ?? 0))) return [];
      used.add(id);
      const plan = batch ? list(event.request?.programs)[id] : event.request;
      const step = list(plan?.actions)[s.stage];
      const row = batch ? list(event.evaluations)[id] : event;
      const grasp = row?.grasp, payload = grasp?.payload;
      if (step?.type !== 'gripper' || step.action !== 'close' || step.receive_from ||
          (step.arm || plan.arm) !== s.arm || (batch && row?.index !== id) ||
          !point(grasp?.xyz_mm) || !point(grasp.rpy_deg) ||
          grasp.xyz_mm.some((n,i) => Math.abs(n-s.tcp_mm[i]) > .1) ||
          payload?.mode !== (s.matched ? 'tracked' : 'static') || payload.samples !== s.matched_points) return [];
      if (pose && (grasp.rpy_deg.some((n,i) => n !== pose.rpy_deg[i]) ||
          grasp.opening_mm !== pose.jaw_mm)) return [];
      pose = {arm:s.arm, step:String(s.stage+1), xyz_mm:grasp.xyz_mm,
              rpy_deg:grasp.rpy_deg, jaw_mm:grasp.opening_mm};
    }
    const label = !batch && !stamp(event.submitted_candidate) ? '本段' : '#'+s.candidates.join(' / #');
    reports.push({...check, pose, label});
  }
  return reports;
}

function pickupSelector(row, choices, jump) {
  const picker = el('select');
  picker.id = 'pickupSelect';
  picker.title = '按候选查看初抓时的点云划分；不表示已执行';
  picker.setAttribute('aria-label', '初抓点云对照');
  const frames = new Map();
  const add = (label, frame) => {
    if (!frame) return;
    picker.append(new Option(label, String(frame.index)));
    frames.set(String(frame.index), frame);
  };
  const none = new Option('初抓对照', '');
  none.disabled = true;
  picker.append(none);
  add('初抓 · 原场景', choices[0].raw);
  for (const choice of choices) add('初抓 '+choice.label, choice.frame);
  picker.onchange = () => {
    const frame = frames.get(picker.value);
    if (frame) jump(frame);
  };
  row.append(picker);
}

function loadDetail({s, frame, pose, label}, active = true) {
  const box = el('div','','loadSummary');
  if (pose) {
    box.dataset.mask = String(active);
    if (!active) {
      box.append(el('strong','初抓归属对照'));
      box.append(el('p','在点云下方选择初抓方案，查看拟抓表面、静态障碍和预检夹姿。','meta'));
      return box;
    }
    box.append(el('strong',join('初抓归属',label, s.matched ? '拟抓 '+s.matched_points+' 点' : '未跟踪负载',
                              '静态 '+s.static_points+' 点')));
    box.append(el('p',join('预检夹姿',poseSummary(pose)),'meta'));
    box.append(el('p',join('展示 '+frame.count+' 点','仅几何预检，不代表夹稳或选中方案。'),'meta'));
    return box;
  }
  box.append(el('strong',join('负载复核',armName(s.arm),
    s.matched ? '表面配准通过' : '未确认表面'),s.matched ? 'good' : 'bad'));
  const sensors = s.wrist ? '头部、侧面和原地持物腕' : '头部和侧面';
  const offset = finite(s.radius_mm) && s.radius_mm > 0 && 'TCP 周围 '+number(s.radius_mm)+' mm';
  box.append(el('p',join(sensors,offset,clock(s.t_ms)),'meta'));
  const text = (n, label) => label+' '+n.toLocaleString('zh-CN');
  box.append(el('p',join(text(s.matched_points,'已配准'),text(s.static_points,'保留为静态'),
    frame ? text(frame.count,'展示')+' 点' : '无对应点云')));
  box.append(el('p','仅计本帧局部回波，不含原锚点。配准不等于夹稳或路径通过。','meta'));
  return box;
}

function loadControls(row, {s, frame, raw, show}, jump, resize, choices) {
  const pickup = choices.length > 0;
  if (pickup) pickupSelector(row, choices, jump);
  else for (const [name, cloud] of [['场景', raw],['复核', frame]]) {
    const button = el('button',name);
    button.disabled = !cloud;
    if (cloud) {
      button.dataset.cloud = cloud.index;
      button.title = '查看'+name+'点云 · '+clock(s.t_ms);
      button.onclick = () => jump(cloud);
    } else button.title = '无对应点云';
    row.append(button);
  }
  const local = el('button','看局部');
  local.id = 'loadFit';
  local.disabled = true;
  local.title = '只缩放至本帧的局部采样，不更改图层';
  local.setAttribute('aria-pressed','false');
  local.onclick = () => resize(local.getAttribute('aria-pressed') !== 'true');
  row.append(local);
  const legend = el('span','','loadLegend');
  for (const [i, name] of [pickup ? '拟抓' : '配准','静态'].entries()) {
    const key = el('button','● '+name,i ? 'staticPoint' : 'matched');
    const count = frame ? (i ? frame.count-s.shown_matched : s.shown_matched) : 0;
    key.title = '显示或隐藏' + (i ? '留作静态障碍的' : pickup ? '拟抓表面的' : '已配准负载的') + count + ' 个采样点';
    key.disabled = !count;
    key.setAttribute('aria-pressed',String(Boolean(count) && show[i]));
    key.onclick = () => {
      show[i] = !show[i];
      key.setAttribute('aria-pressed',String(show[i]));
      repaint(true);
    };
    legend.append(key);
  }
  row.append(legend);
}
