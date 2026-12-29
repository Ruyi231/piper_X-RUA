'use strict';

// World millimetres -> pixel centres of the exact static exposure. T is
// camera-to-world in metres; a negative fx already includes the mirror.
function recordedProjector(calibration) {
  const { K, T_world_cam: t } = calibration || {};
  const square = (a, n) => list(a).length === n && a.every(r => list(r).length === n && r.every(finite));
  if (!square(K, 3) || !square(t, 4) || !K[0][0] || !K[1][1]) return null;
  return xyz => {
    const delta = xyz.slice(0, 3).map((n, i) => n/1000 - t[i][3]);
    const cam = [0,1,2].map(i => delta.reduce((s, d, j) => s + d*t[j][i], 0));
    if (!(cam[2] > 1e-6)) return null;
    const uv = K.slice(0,2).map(row => row.reduce((s, k, i) => s + k*cam[i], 0)/cam[2] + .5);
    return uv.every(finite) ? uv : null;
  };
}

// Inspect the reported numbers, not the extrema of the downsampled preview.
// Only draw a ray if this exact exposure confirms both pixel and optical Z.
function measurementReport(event, events) {
  if (event?.ok !== true) return null;
  const xyz = p => point(p) && p.length === 3;
  const {cam_id:id, u, v} = event.request || {};
  if (event.action === 'pixel_to_3d') {
    const {xyz_mm:p, depth_m:z, observation} = event;
    if (!xyz(p) || event.valid !== true || !finite(z) || z <= 0 ||
        !stamp(u) || u >= 640 || !stamp(v) || v >= 480) return null;
    const result = {xyz:p, depth:z*1000, uv:[u,v]};
    const matches = events.filter(e => stamp(observation) && e.number === observation);
    const shot = matches.length === 1 ? matches[0] : null;
    const meta = shot?.calibration?.[id];
    const uv = recordedProjector(meta)?.(p);
    if (!uv || shot.ok !== true || !stamp(shot.end_ms) || shot.end_ms > event.t_ms ||
        !list(shot.snapshots).includes(id) ||
        Math.hypot(uv[0]-u-.5, uv[1]-v-.5) > .01) return result;
    const t = meta.T_world_cam;
    const eye = p.map((_,i) => t[i][3]*1000);
    const depth = p.reduce((d,n,i) => d+(n-eye[i])*t[i][2],0);
    if (Math.abs(depth-result.depth) <= .05 && opticalFrame({...meta,width:640,height:480},eye)) {
      result.eye = eye;
    }
    return result;
  }
  if (!['get_pointcloud','measure_geometry'].includes(event.action)) return null;
  const {min_mm:lo,max_mm:hi,median_mm:median,span_mm:span,valid_count:count} = event;
  if (!stamp(count) || !count || ![lo,hi,median,span].every(xyz) ||
      span.some((n,i) => n < 0 || Math.abs(hi[i]-lo[i]-n) > .01 ||
        median[i] < lo[i] || median[i] > hi[i])) return null;
  return {lo, hi, median, span, count};
}

function measurementDetail(m) {
  const box = el('div','','measurement');
  const triple = p => p.map(number).join(' / ')+' mm';
  if (m.xyz) {
    box.append(el('strong','像素 '+m.uv.join(', ')+' → XYZ '+triple(m.xyz)));
    box.append(el('p','光学深度 '+number(m.depth)+' mm · '+
      (m.eye ? '虚线连接原相机光心与回波，不是轨迹' : '无匹配标定，仅显示测量点'),'meta'));
  } else {
    box.append(el('strong','ROI · '+m.count.toLocaleString('zh-CN')+' 个有效样本'));
    box.append(el('p','XYZ 跨度 '+triple(m.span)), el('p','逐轴中位数 '+triple(m.median)));
    box.append(el('p','虚框仅为所测点的坐标范围，不是物体尺寸或净空。','meta'));
  }
  return box;
}

function drawMeasurement(ctx, project, m) {
  ctx.save();
  ctx.lineWidth = 1.75;
  ctx.strokeStyle = '#173b67';
  ctx.setLineDash([5,4]);
  ctx.beginPath();
  if (m.xyz) {
    const q = project(m.xyz);
    if (m.eye) {
      const eye = project(m.eye);
      segment(ctx, eye, q);
      ctx.stroke();
      ctx.fillStyle = '#345677';
      ctx.fillRect(eye[0]-4, eye[1]-4, 8, 8);
    }
    ctx.setLineDash([]);
    ctx.beginPath(); ctx.arc(q[0],q[1],7,0,Math.PI*2);
    ctx.fillStyle = '#ffda74'; ctx.fill(); ctx.stroke();
    ctx.beginPath(); ctx.arc(q[0],q[1],2,0,Math.PI*2);
    ctx.fillStyle = '#173b67'; ctx.fill();
  } else {
    const corners = Array.from({length:8}, (_,i) =>
      project(m.lo.map((v,k) => i & (1<<k) ? m.hi[k] : v)));
    for (const [i,q] of corners.entries()) {
      for (const bit of [1,2,4]) if (!(i & bit)) segment(ctx,q,corners[i|bit]);
    }
    ctx.stroke();
  }
  ctx.restore();
}

function projectionCameras(exposure) {
  // A moving wrist during action is not a fixed observer.
  return cameras.filter(({ id }) => ['head_overview', 'table_side'].includes(id) &&
    list(exposure.snapshots).includes(id) && recordedProjector(exposure.calibration?.[id]));
}

function showProjection(exposure, event) {
  play(false);
  const dialog = $('#projected'), canvas = dialog.querySelector('canvas'), ctx = canvas.getContext('2d');
  const picker = dialog.querySelector('select'), controls = dialog.querySelector('.options');
  const status = dialog.querySelector('p'), save = $('#savePlot');
  const groups = [...candidates.values()];
  const enabled = new Set(groups.filter(g => g.visible));
  const has = kind => event.paths.some(p => p.kind === kind);
  const visible = { request: has('request'), preview: has('preview'), connectRequests: false,
    poses: groups.some(g => g.pose),
    collision: point(eventHit(event)?.xyz_mm) || groups.some(g => point(g.row?.collision?.xyz_mm)) };
  const first = indexAt(take.samples, event.t_ms-1)+1, last = indexAt(take.samples, event.end_ms);
  const observed = arms.filter(([id]) => event.executed === true && last > first &&
    event.paths.some(p => p.arm === id) &&
    take.samples.slice(first, last+1).some(s => point(s[id]?.xyz_mm)));
  let image, project;
  picker.replaceChildren(...projectionCameras(exposure).map(c => new Option(c.name, c.id)));
  controls.replaceChildren();

  function toggle(title, color, active, set) {
    const button = el('button');
    if (color) {
      const dot = el('i', '', 'key');
      dot.style.color = color;
      button.append(dot);
    }
    button.append(title);
    button.setAttribute('aria-pressed', String(active));
    button.onclick = () => {
      active = !active;
      button.setAttribute('aria-pressed', String(active));
      set(active);
      paint();
    };
    controls.append(button);
  }
  for (const group of groups) toggle(group.name || '提交', group.color, enabled.has(group),
    value => value ? enabled.add(group) : enabled.delete(group));
  for (const [key, name] of [['request','◇ 航点'], ['preview','┄ 预检'], ['collision','× 拦截']]) {
    if (visible[key]) toggle(name, null, true, value => { visible[key] = value; });
  }
  if (visible.poses) toggle('请求夹姿', null, true, value => { visible.poses = value; });
  for (const [id, color] of observed) {
    visible[id] = true;
    toggle(armName(id)+'实测', color, true, value => { visible[id] = value; });
  }

  function paint() {
    if (!image?.naturalWidth || !project) return;
    ctx.drawImage(image, 0, 0);
    ctx.save();
    ctx.beginPath(); ctx.rect(0, 0, 640, 480); ctx.clip();
    ctx.lineJoin = ctx.lineCap = 'round';
    const legend = [];
    for (const [id, color] of observed) if (visible[id]) {
      trace(ctx, project, id, 'white', first, last, 5);
      trace(ctx, project, id, color, first, last, 3.5);
      legend.push([color, armName(id)+'实测']);
    }
    for (const g of groups) if (enabled.has(g)) {
      for (const path of g.paths) curve(ctx, project, path, g.color, visible);
      if (visible.poses && g.pose) drawJaw(ctx, project, g.pose, g.color);
      legend.push([g.color, g.name || '提交']);
    }
    failure(ctx, project, eventHit(event)?.xyz_mm, '', visible);
    for (const g of groups) if (enabled.has(g)) {
      failure(ctx, project, g.row?.collision?.xyz_mm, '#' + g.index, visible);
    }
    ctx.restore();
    ctx.fillStyle = '#ffffff'; ctx.fillRect(0, 480, 640, 34);
    ctx.font = 'bold 13px "Microsoft YaHei",sans-serif';
    ctx.fillStyle = '#18374c';
    const caption = `事件 #${event.number}  ·  ${picker.selectedOptions[0].text}`;
    ctx.fillText(caption, 10, 502);
    let x = 30 + ctx.measureText(caption).width;
    if (legend.length > 5) ctx.fillText(legend.length + ' 个候选', x, 502);
    else for (const [color, text] of legend) {
      ctx.fillStyle = color;
      ctx.fillText(text, x, 502);
      x += ctx.measureText(text).width + 14;
    }
    ctx.textAlign = 'right';
    ctx.fillStyle = '#486078';
    const hit = visible.collision && (point(eventHit(event)?.xyz_mm) ||
      groups.some(g => enabled.has(g) && point(g.row?.collision?.xyz_mm)));
    ctx.fillText(join(enabled.size && visible.poses && '→ 夹姿', enabled.size && visible.request && '◇ 航点', enabled.size && visible.preview && '虚线 预检',
                      observed.some(([id]) => visible[id]) && '实线 实测', hit && '× 拦截'), 628, 502);
    ctx.textAlign = 'left';
  }

  function load() {
    const id = picker.value;
    if (image) image.onload = image.onerror = null;
    save.disabled = true;
    project = recordedProjector(exposure.calibration[id]);
    ctx.clearRect(0,0,640,514);
    status.textContent = '载入中…';
    image = new Image();
    image.onerror = () => { status.textContent = '无有效观测原图，不叠加到其他帧。'; };
    image.onload = () => {
      if (!project || image.naturalWidth !== 640 || image.naturalHeight !== 480) {
        project = null;
        return image.onerror();
      }
      status.textContent = `静态观测 #${exposure.number} · 线条不区分遮挡。预检只画已编译部分，实测缺口不连线。`;
      if (groups.some(g => g.pose)) status.textContent += ' 请求夹姿：箭头指向 TCP，圆点为 +Y，虚线不表示实际开度。';
      save.disabled = false;
      paint();
    };
    const url = source.photo(exposure.number, id);
    if (url) image.src = url;
    else image.onerror();
  }
  picker.onchange = load;
  save.onclick = () => {
    const link = el('a');
    link.href = canvas.toDataURL('image/png');
    link.download = take.id + '-' + event.number + '-' + picker.value + '.png';
    link.click();
  };
  $('#closePlot').onclick = () => dialog.close();
  dialog.onclose = () => {
    image.onload = image.onerror = picker.onchange = save.onclick = null;
    controls.replaceChildren();
    ctx.clearRect(0,0,640,514);
  };
  dialog.showModal();
  load();
}
