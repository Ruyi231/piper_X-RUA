'use strict';

// Pair only this request's original observation and its recorded mask.
// The acquisition clock may be shared; the file index is not a list position.
function loadReport(event, clouds) {
  const s = event?.load_check;
  if (!s || !stamp(event.number) || !stamp(s.t_ms) || s.t_ms < event.t_ms ||
      (stamp(event.end_ms) && s.t_ms > event.end_ms) || !['left','right'].includes(s.arm) ||
      ![s.matched_points,s.static_points,s.shown_matched].every(stamp) ||
      typeof s.matched !== 'boolean' || s.matched !== (s.matched_points > 0) ||
      s.shown_matched > s.matched_points || s.matched !== (s.shown_matched > 0) ||
      typeof s.wrist !== 'boolean') return null;
  const frames = clouds.filter(f => f.event === event.number && f.t_ms === s.t_ms);
  const masks = frames.filter(f => f.color === 'registration' && stamp(s.cloud) && f.index === s.cloud);
  const raw = frames.filter(f => f.color !== 'registration');
  const frame = masks.length === 1 && stamp(masks[0].count) && masks[0].count >= s.shown_matched &&
    masks[0].count-s.shown_matched <= s.static_points ? masks[0] : null;
  return {s, frame, raw:raw.length === 1 ? raw[0] : null, show:[true,true]};
}

function loadDetail({s, frame}) {
  const box = el('div','','loadSummary');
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

function loadControls(row, {s, frame, raw, show}, jump, resize) {
  for (const [name, cloud] of [['场景', raw],['复核', frame]]) {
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
  local.title = '只缩放至本帧负载复核采样，不更改图层';
  local.setAttribute('aria-pressed','false');
  local.onclick = () => resize(local.getAttribute('aria-pressed') !== 'true');
  row.append(local);
  const legend = el('span','','loadLegend');
  for (const [i, name] of ['配准','静态'].entries()) {
    const key = el('button','● '+name,i ? 'staticPoint' : 'matched');
    const count = frame ? (i ? frame.count-s.shown_matched : s.shown_matched) : 0;
    key.title = '显示或隐藏' + (i ? '留作静态障碍的' : '已配准负载的') + count + ' 个采样点';
    key.disabled = !count;
    key.setAttribute('aria-pressed',String(Boolean(count)));
    key.onclick = () => {
      show[i] = !show[i];
      key.setAttribute('aria-pressed',String(show[i]));
      repaint(true);
    };
    legend.append(key);
  }
  row.append(legend);
}
