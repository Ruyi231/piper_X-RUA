'use strict';

// Recording is independent of command admission, motion mode and ESC.
// Never navigate away from the live controls when an operator finishes a take.
(() => {
  const control = document.querySelector('#record');
  const history = document.querySelector('#history');
  const status = document.querySelector('#recordNotice');
  const time = document.querySelector('#recordTime');
  const label = document.querySelector('#recordLabel');
  let active = null;
  let pending = false;
  let busy = false;
  let revision = 0;
  let timer;

  function notify(message) {
    status.textContent = message;
    clearTimeout(timer);
    timer = setTimeout(() => { status.textContent = ''; }, 4400);
  }

  function saved(id) {
    if (/^[0-9a-f]{32}$/.test(id)) {
      history.href = '/replay.html?id=' + id;
      history.classList.add('saved');
    }
  }

  function paint(take) {
    active = take;
    control.setAttribute('aria-pressed', String(!!take));
    const hint = take ? '停止录制并保存' : '开始录制';
    control.setAttribute('aria-label', hint);
    label.textContent = take ? '停止' : '录制';
    const seconds = Math.floor((take?.duration_ms || 0) / 1000);
    const pair = n => String(n).padStart(2, '0');
    time.textContent = take ? pair(Math.floor(seconds/60)) + ':' + pair(seconds%60) : '';
    control.title = take ? hint + ' · ' + (take.bytes / 1048576).toFixed(1) + ' MiB · 丢弃 ' + take.dropped
      : '开始录制四路视频、点云和 RUA 轨迹 · 最多 15 分钟或约 768 MiB';
    control.disabled = false;
  }

  async function request(path, method, timeout) {
    const response = await fetch('/api/recordings/' + path, {
      method, cache: 'no-store', priority: 'low', signal: AbortSignal.timeout(timeout),
    });
    if (!response.ok) throw Error(response.status);
    return response.json();
  }

  async function refresh() {
    if (busy || pending || document.hidden) return;
    busy = true;
    const current = revision;
    try {
      const data = await request('status', 'GET', 3500);
      if (current !== revision) return;
      if (!data.active && active) {
        saved(active.id);
        notify('录制已结束，请到任务回放查看保存状态');
      }
      paint(data.active);
    } catch {
      if (current === revision) {
        control.disabled = true;
        control.title = '暂时无法确认服务端录制状态';
        time.textContent = active ? '--:--' : '';
      }
    } finally {
      busy = false;
    }
  }

  control.addEventListener('click', async () => {
    if (pending || control.disabled) return;
    pending = true;
    revision++;
    control.disabled = true;
    try {
      const reply = await request(active ? 'stop' : 'start', 'POST', 15000);
      if (!reply.ok) notify(reply.message || '录制状态已改变，请核实');
      else if (active) {
        saved(reply.id);
        paint(null);
        notify(reply.message || '已保存 · 点击「回放」查看四路视频和轨迹');
      } else {
        history.classList.remove('saved');
        history.href = '/replay.html';
        paint({ id: reply.id, duration_ms: 0, bytes: 0, dropped: 0 });
      }
    } catch {
      notify('未收到录制回执，正在核实状态；未重发');
    } finally {
      pending = false;
      refresh();
    }
  });
  document.addEventListener('visibilitychange', refresh);
  setInterval(refresh, 1000);
  refresh();
})();
