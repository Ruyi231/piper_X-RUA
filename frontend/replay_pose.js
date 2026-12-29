'use strict';

// Only explicit command fields and sampled TCP telemetry. Never infer a
// missing orientation, jaw width or successful grasp from a trajectory.
function recordedPoses(event) {
  const req = event?.request;
  if (!req || typeof req !== 'object') return [];
  const poses = [];
  const add = (index, arm, xyz, rpy, step, opening) => {
    if (!point(xyz) || !point(rpy)) return;
    poses.push({index, arm, xyz_mm: xyz, rpy_deg: rpy, step, jaw_mm: opening});
  };
  if (['evaluate_grasp', 'evaluate_grasps', 'inspect_grasps'].includes(event.action)) {
    const rows = event.action === 'evaluate_grasp' ? [req] : list(req.candidates);
    rows.forEach((p, i) => add(i, req.arm, p?.xyz_mm, p?.rpy_deg, null, p?.opening_mm));
    return poses;
  }
  const batch = list(req.programs);
  for (const [i, plan] of (batch.length ? batch : [req]).entries()) {
    const index = batch.length ? i : event.submitted_candidate ?? 0;
    const actions = Array.isArray(plan?.actions) ? plan.actions : [plan];
    for (const [j, a] of actions.entries()) {
      if (!a) continue;
      const arm = a.arm || plan.arm;
      add(index, arm, a.target_xyz_mm, a.target_rpy_deg, String(j+1));
      list(a.waypoints).forEach((p,k) => add(index, arm, p?.xyz_mm, p?.rpy_deg, (j+1)+'.'+(k+1)));
    }
  }
  return poses;
}

// World XYZ extrinsic RPY: columns Y and Z of Rz Ry Rx. Arrow from the
// back of the tool toward the TCP (-Z); a dot distinguishes local +Y.
function jawGlyph(pose) {
  if (!point(pose?.xyz_mm) || !point(pose.rpy_deg)) return null;
  const [r,p,y] = pose.rpy_deg.map(v => v*Math.PI/180);
  const [sr,sp,sy] = [r,p,y].map(Math.sin);
  const [cr,cp,cy] = [r,p,y].map(Math.cos);
  const across = [cy*sp*sr-sy*cr, sy*sp*sr+cy*cr, cp*sr];
  const back = [cy*sp*cr+sy*sr, sy*sp*cr-cy*sr, cp*cr];
  const known = finite(pose.jaw_mm) && pose.jaw_mm >= 0 && pose.jaw_mm <= 100;
  const half = known ? pose.jaw_mm/2 : 15;
  const offset = (dy, dz) => pose.xyz_mm.slice(0,3).map((v,i) => v + across[i]*dy + back[i]*dz);
  return {known, tips: [offset(-half,0), offset(half,0)], tail: offset(0,32), center: pose.xyz_mm};
}

function drawJaw(ctx, project, pose, color) {
  const glyph = jawGlyph(pose);
  if (!glyph) return;
  const [a,b,tail,tip] = [...glyph.tips, glyph.tail, glyph.center].map(project);
  if (!a || !b || !tail || !tip) return;
  ctx.save();
  ctx.lineJoin = ctx.lineCap = 'round';
  const angle = Math.atan2(tip[1]-tail[1], tip[0]-tail[0]);
  for (const outline of [true, false]) {
    ctx.strokeStyle = ctx.fillStyle = outline ? 'white' : color;
    ctx.lineWidth = outline ? 5.5 : 2.5;
    ctx.setLineDash(glyph.known ? [] : [4,4]);
    ctx.beginPath();
    segment(ctx, a, b);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.beginPath();
    segment(ctx, tail, tip);
    if (Math.hypot(tip[0]-tail[0], tip[1]-tail[1]) > 6) {
      for (const delta of [-.55,.55]) {
        segment(ctx, tip, [tip[0]-7*Math.cos(angle+delta), tip[1]-7*Math.sin(angle+delta)]);
      }
    }
    ctx.stroke();
    ctx.beginPath();
    ctx.arc(b[0],b[1],outline ? 4.5 : 3,0,2*Math.PI);
    ctx.fill();
  }
  ctx.restore();
}

function poseSummary(p) {
  return join(armName(p.arm), p.step && '动作 '+p.step, 'RPY '+p.rpy_deg.map(number).join('/')+'°',
              finite(p.jaw_mm) && '预开 '+number(p.jaw_mm)+' mm');
}

function posePicker(group) {
  if (!group.poses?.length || group.poses[0].step == null) return;
  const picker = el('select', null, 'posePicker');
  picker.setAttribute('aria-label', join(group.name, '请求姿态'));
  picker.append(new Option(join(group.name, '查看请求姿态（不推断开度）'), ''));
  group.poses.forEach((p,i) => picker.append(new Option(poseSummary(p), String(i))));
  picker.onchange = () => {
    group.pose = picker.value === '' ? null : group.poses[Number(picker.value)];
    if (group.pose) group.visible = true;
    updateCandidates();
    fitData();
    repaint(true);
  };
  detail.append(picker);
}
