'use strict';

// Read only the exposures in this event. Never derive an optical centre from
// the TCP, the requested yaw, a fixed offset, or another recording.
function inspectionReport(event, clouds) {
  const scan = event?.inspection;
  if (!scan || !Array.isArray(scan.views)) return null;
  const geometry = event.geometry;
  const xyz = p => point(p) && p.length === 3;
  const anchor = xyz(geometry?.anchor_mm) ? geometry.anchor_mm : null;
  const wrist = id => id === 'left_wrist' || id === 'right_wrist';
  const frames = clouds.filter(c => stamp(event.number) && c.event === event.number &&
    c.t_ms >= event.t_ms && (!stamp(event.end_ms) || c.t_ms <= event.end_ms));
  const tagged = frames.some(f => Object.hasOwn(f, 'inspection_view'));
  const lookup = (row, ordinal) => {
    if (tagged) {
      const matches = frames.filter(f => f.inspection_view?.ordinal === ordinal);
      const meta = matches[0]?.inspection_view;
      if (matches.length !== 1 || meta.camera !== row.camera) return null;
      const pos = list(meta.T_world_cam).slice(0, 3).map(r => r?.[3]);
      if (!xyz(pos) || (xyz(row.origin_mm) &&
          pos.some((v, i) => Math.abs(v*1000-row.origin_mm[i]) > .01))) return null;
      return matches[0];
    }
    // Original format: only associate a complete, ordered series. One
    // remaining cloud from two exposures cannot be labelled W1 or W2.
    const source = (wrist(row.camera) ? '近拍 · ' : '观察基准 · ') + row.camera;
    const matching = frames.filter(f => f.source === source);
    const poses = scan.views.filter(v => v?.camera === row.camera);
    if (matching.length !== poses.length || matching.some((f,i) => i && matching[i-1].t_ms >= f.t_ms)) return null;
    return matching[poses.indexOf(row)];
  };
  const rows = [];
  let count = 0;
  for (const [i, row] of scan.views.entries()) {
    const id = row?.camera;
    if (!wrist(id) && id !== 'head_overview' && id !== 'table_side') continue;
    const number = wrist(id) ? ++count : null;
    const name = number ? 'W'+number+' '+(id === 'left_wrist' ? '左腕' : '右腕') :
      id === 'head_overview' ? '头部' : '侧面';
    const frame = lookup(row, i);
    const origin = xyz(row.origin_mm) ? row.origin_mm : null;
    rows.push({name, number, origin, row, frame, frustum: opticalFrame(frame?.inspection_view, origin)});
  }
  const wrists = rows.filter(v => v.number);
  const [a, b] = wrists;
  const pair = wrists.length === 2 && a.origin && b.origin && a.row.camera === b.row.camera;
  const span = pair ? Math.hypot(...a.origin.map((v, i) => v-b.origin[i])) : null;
  const mismatch = finite(span) && finite(scan.baseline_mm) && Math.abs(span-scan.baseline_mm) > .03;
  const yaw = scan.view_yaw_deg ?? event.request?.view_yaw_deg;
  const summary = geometry?.scope === 'visible_patch' || geometry?.instance_confirmed === false
    ? '仅局部表面，实例未确认' : geometry?.low_evidence === true ? '表面证据不足' : '';
  const fusion = frames.filter(f => f.source === '选区 · 融合表面');
  const atRest = scan.mode === 'off' || scan.reason === 'sufficient';
  return {rows, wrists, atRest, anchor, span, yaw, mismatch, summary, fusion: fusion.length === 1 ? fusion[0] : null};
}

// A short wire frame indicates measured orientation only. It is not a map
// of observed free space. Older archives lack calibration: no pyramid.
function opticalFrame(meta, origin) {
  const valid = (a, n) => Array.isArray(a) && a.length === n && a.every(row => list(row).length === n && row.every(finite));
  if (!origin || !valid(meta?.K, 3) || !valid(meta.T_world_cam, 4)) return null;
  const { K, width, height, T_world_cam: t } = meta;
  // The archive contains rectangular pixels and a proper optical basis.
  // A reflection is encoded in signed fx only, never in the extrinsics.
  if (!stamp(width) || !width || !stamp(height) || !height ||
      Math.abs(K[0][0]) < 1 || K[1][1] < 1 || K[0][1] || K[1][0] ||
      K[2].some((v,i) => v !== Number(i === 2)) ||
      t[3].some((v,i) => v !== Number(i === 3))) return null;
  const basis = t.slice(0,3).map(r => r.slice(0,3));
  const [a,b,c] = basis;
  const cross = [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]];
  if (basis.some(r => Math.abs(Math.hypot(...r)-1) > .001) ||
      Math.abs(a.reduce((s, n, i) => s+n*b[i], 0)) > .001 ||
      cross.some((n,i) => Math.abs(n-c[i]) > .001)) return null;
  const corners = [[0,0],[width,0],[width,height],[0,height]].map(([u,v]) => {
    const x = (u-.5-K[0][2])/K[0][0], y = (v-.5-K[1][2])/K[1][1];
    return basis.map(([a,b,c], i) => origin[i]+24*(a*x+b*y+c));
  });
  return corners.every(point) ? corners : null;
}

function inspectionDetail(report, jump) {
  const section = el('div', '', 'inspection');
  if (report.summary) section.append(el('strong', report.summary, 'warning'));
  const info = join(finite(report.yaw) && '请求方位 '+number(report.yaw)+'°',
    finite(report.span) && '实测光心距 '+number(report.span)+' mm',
    report.mismatch && '与回执基线不一致');
  if (info) section.append(el('p', info, report.mismatch ? 'bad' : 'meta'));
  if (!report.rows.length) {
    section.append(el('p', report.atRest ? '仅固定视角' : '未记录近拍机位', 'meta'));
    return section;
  }
  const grid = el('div', '', 'viewStats');
  for (const s of ['机位','距锚点','选区 / 局部样本']) grid.append(el('span',s,'meta'));
  const count = n => stamp(n) ? n.toLocaleString('zh-CN') : '—';
  for (const {row, name, frame} of report.rows) {
    const link = el(frame ? 'button' : 'span',name);
    if (frame) {
      link.title = '定位点云 · '+clock(frame.t_ms);
      link.dataset.cloud = frame.index;
      link.onclick = () => jump(frame);
    }
    const range = finite(row.range_mm) && row.range_mm >= 0 ? number(row.range_mm)+' mm' : '—';
    const hits = row.target_points ?? row.patch_points ?? row.near_anchor;
    const samples = el('span', count(hits)+' / '+count(row.points));
    samples.title = '回执中的选区或锚点附近样本数 / 局部样本数，不是独立体素或抓取成功率';
    grid.append(link, el('span', range), samples);
  }
  section.append(grid, el('p','虚线为光心与锚点的连线，不表示光轴、轨迹或可见范围。','meta'));
  return section;
}

function drawInspection(ctx, project, report, index) {
  const views = report.wrists.filter(v => v.origin);
  if (!views.length) return;
  const origins = views.map(v => project(v.origin));
  const aim = report.anchor && project(report.anchor);
  ctx.save();
  ctx.lineWidth = 1.6;
  if (finite(report.span) && !report.mismatch) {
    ctx.setLineDash([1,4]);
    ctx.strokeStyle = '#54758c';
    ctx.beginPath();
    segment(ctx, origins[0], origins[1]);
    ctx.stroke();
  }
  if (aim) {
    ctx.setLineDash([5,5]);
    ctx.strokeStyle = '#9c5618';
    ctx.beginPath();
    for (const o of origins) segment(ctx, o, aim);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.beginPath();
    ctx.arc(aim[0],aim[1],6,0,Math.PI*2);
    ctx.fillStyle = '#fff6b2'; ctx.fill();
    ctx.strokeStyle = '#293f59'; ctx.stroke();
    ctx.beginPath(); ctx.arc(aim[0],aim[1],2,0,Math.PI*2);
    ctx.fillStyle = '#293f59'; ctx.fill();
  }
  const overlap = origins.length === 2 &&
    Math.hypot(origins[0][0]-origins[1][0], origins[0][1]-origins[1][1]) < 46;
  ctx.setLineDash([]);
  ctx.font = 'bold 12px "Segoe UI", sans-serif';
  ctx.textBaseline = 'middle'; ctx.textAlign = 'center';
  for (const [i, v] of views.entries()) {
    const active = v.frame?.index === index && stamp(index);
    const color = active ? '#a24e16' : '#435e7a';
    const o = origins[i];
    if (v.frustum) {
      const corners = v.frustum.map(project);
      ctx.beginPath();
      for (const [k, p] of corners.entries()) {
        segment(ctx, o, p); segment(ctx, p, corners[(k+1)%4]);
      }
      ctx.strokeStyle = color; ctx.lineWidth = 1.25; ctx.stroke();
    }
    const x = o[0]+(overlap ? (i ? 23 : -23) : 0), y = o[1]-16;
    ctx.beginPath(); segment(ctx,o,[x,y]);
    ctx.strokeStyle = color; ctx.lineWidth = 1.5; ctx.stroke();
    ctx.beginPath(); ctx.arc(o[0],o[1],active ? 6 : 4.5,0,Math.PI*2);
    ctx.fillStyle = color; ctx.fill(); ctx.strokeStyle = '#fff'; ctx.stroke();
    ctx.beginPath(); ctx.roundRect(x-16,y-10,32,20,5);
    ctx.fillStyle = color; ctx.fill(); ctx.stroke();
    ctx.fillStyle = '#fff'; ctx.fillText('W'+v.number,x,y);
  }
  ctx.restore();
}
