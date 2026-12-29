'use strict';

// Only uses the sealed manifest already loaded by replay.js. No sampling,
// command inference, networking or interpolation across missing readings.
function signalChart(root, colors, formatTime, seekTo) {
  const toggle = root.querySelector('#chartToggle');
  const panel = root.querySelector('#signals');
  const table = root.querySelector('table');
  const picker = panel.querySelector('select');
  const canvas = panel.querySelector('canvas');
  const range = panel.querySelector('input');
  const cursor = panel.querySelector('i');
  const labels = colors.map(([side]) => panel.querySelector('.' + side));
  let recording, current = 0, at = -1;
  const valid = Number.isFinite;
  const value = (arm, key, n) => n == null ? arm?.[key] : arm?.[key]?.[n];

  function update(data, ms, sampleIndex) {
    const changed = recording !== data;
    recording = data;
    current = ms;
    at = sampleIndex;
    toggle.disabled = !data?.samples.length;
    if (toggle.disabled && !panel.hidden) show(false);
    if (panel.hidden) return;
    if (changed) draw();
    range.value = ms;
    range.setAttribute('aria-valuetext', formatTime(ms));
    cursor.style.left = (ms / Math.max(1, data.duration_ms) * 100) + '%';
    const [key, n] = picker.value.split(':');
    const row = data.samples[at];
    // Don't turn missing force feedback into zero or a stale positive grip.
    colors.forEach(([side], i) => {
      const x = row && ms - row.t_ms <= 250 ? value(row[side], key, n) : null;
      labels[i].textContent = (i ? '右 ' : '左 ') + (valid(x) ? x.toFixed(1) : '—');
    });
  }

  function draw() {
    if (panel.hidden || !recording) return;
    const width = canvas.clientWidth, height = canvas.clientHeight;
    const x0 = 45, y0 = 5, x1 = width - 10, y1 = height - 21;
    if (x1 <= x0 || y1 <= y0) return;
    const scale = Math.min(devicePixelRatio || 1, 2);
    canvas.width = Math.round(width * scale);
    canvas.height = Math.round(height * scale);
    const ctx = canvas.getContext('2d');
    ctx.scale(scale, scale);
    const total = Math.max(1, recording.duration_ms);
    range.max = total;
    const [key, n] = picker.value.split(':');
    let lo = Infinity, hi = -Infinity;
    for (const row of recording.samples) {
      for (const [side] of colors) {
        const x = value(row[side], key, n);
        if (valid(x)) { lo = Math.min(lo, x); hi = Math.max(hi, x); }
      }
    }
    ctx.textBaseline = 'middle';
    ctx.font = '11px Consolas, monospace';
    ctx.fillStyle = '#586e86';
    if (!valid(hi)) {
      ctx.textAlign = 'center';
      ctx.fillText('无此项实测数据', width / 2, height / 2);
      return;
    }
    // Fixed axes for known units, otherwise a tight range with a minimum
    // span so tiny encoder noise does not masquerade as large movement.
    if (key === 'jaw_mm') { lo = Math.min(0, lo); hi = Math.max(100, hi); }
    else if (key === 'pad_normal_n') { lo = Math.min(0, lo); hi = Math.max(1, hi); }
    else if (hi-lo < 2) { lo -= 1; hi += 1; }
    const margin = (hi - lo) * .055;
    const X = t => x0 + (x1-x0) * t / total;
    const Y = y => y1 - (y1-y0) * (y-lo+margin) / (hi-lo+2*margin);
    ctx.strokeStyle = '#dce5ed';
    ctx.lineWidth = 1;
    ctx.textAlign = 'right';
    for (const v of [hi, (hi+lo)/2, lo]) {
      const y = Y(v);
      ctx.fillText(v.toFixed(hi-lo < 10 ? 1 : 0), x0-6, y);
      ctx.beginPath(); ctx.moveTo(x0, y); ctx.lineTo(x1, y); ctx.stroke();
    }
    const ticks = Math.max(2, Math.min(6, Math.floor((x1-x0)/66)));
    for (let i = 0; i <= ticks; i++) {
      ctx.textAlign = i === 0 ? 'left' : i === ticks ? 'right' : 'center';
      const time = total * i / ticks;
      ctx.fillText(total < 6000 ? (time/1000).toFixed(1)+'s' : formatTime(time, false), X(time), height-8);
    }
    for (const [side, color] of colors) {
      ctx.beginPath();
      ctx.strokeStyle = ctx.fillStyle = color;
      ctx.setLineDash(side === 'left' ? [] : [4, 3]);
      ctx.lineWidth = 1.8;
      let prev, last;
      for (const row of recording.samples) {
        const v = value(row[side], key, n);
        if (!valid(v)) { prev = null; continue; }
        const x = X(row.t_ms), y = Y(v);
        if (!valid(prev) || row.t_ms-last > 250 || (key === 'rpy_deg' && Math.abs(v-prev) > 180)) {
          ctx.moveTo(x, y);
          ctx.fillRect(x-1, y-1, 2, 2);
        } else ctx.lineTo(x, y);
        prev = v;
        last = row.t_ms;
      }
      ctx.stroke();
    }
  }

  function show(open) {
    panel.hidden = !open;
    table.hidden = open;
    toggle.textContent = open ? '数值' : '曲线';
    toggle.title = open ? '查看当前实测值' : '查看整段实测曲线';
    toggle.setAttribute('aria-pressed', String(open));
    if (open) {
      draw();
      update(recording, current, at);
    }
  }
  toggle.onclick = () => show(panel.hidden);
  picker.onchange = () => { draw(); update(recording, current, at); };
  range.oninput = () => seekTo(Number(range.value));
  new ResizeObserver(draw).observe(canvas);
  return update;
}
