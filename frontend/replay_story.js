'use strict';

// A receipt belongs to its request, a stage to a uniquely matched sensor
// sample. Never assign the duration of a program to imagined sub-motions.
function storyRows({events, samples, duration_ms}) {
  const rows = [], spans = [];
  const cover = new Int32Array(samples.length+1);
  events.forEach((event, eventIndex) => {
    const start = event.t_ms;
    if (!stamp(start) || start > duration_ms) return;
    const stop = event.end_ms;
    const name = '#'+(stamp(event.number) ? event.number : '?');
    const title = join(name,term(event.action),stamp(event.submitted_candidate) && '方案 #'+event.submitted_candidate);
    if (!stamp(stop) || stop < start || stop > duration_ms || event.code === 'IN_PROGRESS') {
      rows.push({eventIndex, start, t_ms:start, kind:'open', title, label:'未记录完整回执'});
      return;
    }
    const evaluated = list(event.evaluations);
    const passed = evaluated.filter(r => r?.ok === true).length;
    const diagnostic = event.preflight === 'physics';
    const status = event.ok === false ? event.code || '失败' : event.ok !== true ? '状态未知' :
      evaluated.length ? passed+'/'+evaluated.length+(diagnostic ? ' 诊断通过' : ' 预检通过') :
      diagnostic ? '诊断完成' : '请求成功';
    const readOnly = diagnostic || event.action === 'compare_programs';
    const actual = event.executed === false ? '未实动' : event.executed === true && !readOnly ? '含实动' : '实动未知';
    const failed = event.ok === false || (event.ok === true && evaluated.length && !passed);
    rows.push({eventIndex, start, t_ms:stop, kind:'receipt', title, label:join(status,actual),
               tone:failed ? 'bad' : event.ok === true ? 'good' : ''});
    if (event.executed !== true || readOnly) return;
    const lo = indexAt(samples,start-1)+1, hi = indexAt(samples,stop)+1;
    cover[lo]++;
    cover[hi]--;
    spans.push({eventIndex, lo, hi, name});
  });
  for (let i=1; i<cover.length; i++) cover[i] += cover[i-1];
  for (const {eventIndex,lo,hi,name} of spans) {
    const last = new Map(), steps = list(events[eventIndex].steps);
    for (let j=lo; j<hi; j++) {
      const s = samples[j], arm = s.arm, step = steps[s.step], pose = s[arm];
      if (cover[j] !== 1 || samples[j-1]?.t_ms === s.t_ms || samples[j+1]?.t_ms === s.t_ms ||
          !stamp(s.step) || !['left','right'].includes(arm) || !point(pose?.xyz_mm) ||
          !s.stage || s.stage === 'planning' || s.stage !== step?.stage || arm !== step.arm) continue;
      const prior = last.get(s.step);
      const start = prior && s.t_ms-prior.t_ms <= SAMPLE_GAP_MS ? prior.start : s.t_ms;
      const title = join(name+'.'+(s.step+1), armName(arm), term(s.stage));
      const label = join('Z '+number(pose.xyz_mm[2])+' mm', finite(pose.jaw_mm) && '开度 '+number(pose.jaw_mm)+' mm');
      last.set(s.step, {eventIndex,start,t_ms:s.t_ms,kind:'sample',step:s.step,title,label,arm});
    }
    rows.push(...last.values());
  }
  return rows.sort((a,b) => a.t_ms-b.t_ms || a.eventIndex-b.eventIndex || Number(b.kind==='sample')-Number(a.kind==='sample'));
}

function storyImage(times, row) {
  const i = indexAt(times, row.t_ms);
  if (i < 0 || row.t_ms-times[i] > SAMPLE_GAP_MS ||
      (row.kind === 'sample' && times[i] < row.start)) return -1;
  return i;
}

function paintStory(canvas, row, frameTime, image) {
  const ctx = canvas.getContext('2d');
  const text = (value, x, y, width, size, color, weight=500) => {
    ctx.fillStyle = color;
    ctx.font = weight+' '+size+'px "Segoe UI","Microsoft YaHei UI",sans-serif';
    ctx.fillText(value,x,y,width);
  };
  const tone = row.tone === 'bad' ? '#b12837' : row.arm === 'right' ? '#6650b9' :
    row.kind === 'sample' || row.tone === 'good' ? '#007970' : '#50667c';
  ctx.fillStyle = 'white';
  ctx.fillRect(0,0,640,600);
  if (image) ctx.drawImage(image,0,0,640,480);
  else {
    ctx.fillStyle = '#e3eaf1';
    ctx.fillRect(0,0,640,480);
    ctx.textAlign = 'center';
    text(frameTime == null ? '无同步帧' : '画面不可读',320,235,580,34,'#50667c');
    ctx.textAlign = 'left';
  }
  ctx.fillStyle = '#10283ee0';
  ctx.fillRect(0,424,640,56);
  const kind = {receipt:'回执',sample:'实测',open:'请求'}[row.kind];
  text(kind+'  '+clock(row.t_ms),18,463,325,31,'white',600);
  if (image) {
    ctx.textAlign = 'right';
    const delay = row.t_ms-frameTime;
    text((frameTime < row.start ? '请求前帧' : '画面')+(delay ? ' −'+delay+' ms' : ' 同时刻'),623,461,270,27,'#e0f4ff');
    ctx.textAlign = 'left';
  }
  ctx.fillStyle = tone;
  ctx.fillRect(0,480,8,120);
  text(row.title,24,530,590,35,'#172d44',650);
  text(row.label,24,577,590,30,tone,600);
}

function saveStory(cards, title, name, signal) {
  const sheet = el('canvas');
  const cols = Math.min(4,cards.length);
  sheet.width = 656*cols+16;
  sheet.height = 616*Math.ceil(cards.length/cols)+100;
  const pen = sheet.getContext('2d');
  pen.fillStyle = '#edf3f8';
  pen.fillRect(0,0,sheet.width,sheet.height);
  pen.fillStyle = '#172d44';
  pen.font = '600 34px "Microsoft YaHei UI", sans-serif';
  pen.fillText(title,24,58,sheet.width-48);
  cards.forEach((card,i) => pen.drawImage(card,16+656*(i%cols),84+616*Math.floor(i/cols)));
  sheet.toBlob(blob => {
    if (signal.aborted || !blob) return;
    const link = el('a');
    link.href = URL.createObjectURL(blob);
    link.download = name+'.png';
    link.click();
    setTimeout(()=>URL.revokeObjectURL(link.href),30000);
  },'image/png');
}

function installStory() {
  const dialog = $('#story'), grid = $('#storyGrid'), camera = $('#storyCam'), scope = $('#storyScope');
  const prev = $('#storyPrev'), next = $('#storyNext'), save = $('#storySave'), pageSize = 12;
  for (const {id,name} of cameras) camera.append(new Option(name,id));
  let all, page, batch;
  function paint() {
    batch?.abort();
    batch = new AbortController();
    const signal = AbortSignal.any([batch.signal,session.signal]);
    const rows = all.filter(r => !scope.value || (scope.value === 'sample') === (r.kind === 'sample'));
    const start = page*pageSize, count = Math.ceil(rows.length/pageSize);
    const current = rows.slice(start,start+pageSize), key = camera.value, times = take.cameras[key];
    prev.disabled = page <= 0;
    next.disabled = page+1 >= count;
    save.disabled = true;
    const pageText = (page+1)+' / '+count;
    $('#storyCount').textContent = rows.length+' 张 · '+pageText;
    const cards = current.map(row => {
      const button = el('button'), canvas = el('canvas');
      canvas.width = 640;
      canvas.height = 600;
      button.dataset.ms = row.t_ms;
      button.dataset.frame = storyImage(times,row);
      button.dataset.loaded = 'false';
      label(button,join(clock(row.t_ms),row.title,row.label));
      button.append(canvas);
      button.onclick = () => {
        dialog.close();
        const event = take.events[row.eventIndex];
        const own = take.clouds.findLastIndex(c => stamp(event.number) && c.event === event.number &&
          c.t_ms >= event.t_ms && c.t_ms <= row.t_ms &&
          !(event.action === 'compare_programs' && c.color === 'pickup'));
        renderTime(row.t_ms, true, row.eventIndex, own);
        detail.querySelector('.stageJump.active')?.scrollIntoView({block:'nearest'});
      };
      return button;
    });
    grid.replaceChildren(...cards);
    grid.scrollTop = 0;
    let cursor = 0;
    async function worker() {
      while (!signal.aborted && cursor < cards.length) {
        const i = cursor++, card = cards[i], index = Number(card.dataset.frame);
        let image;
        try {
          if (index >= 0) {
            const blob = await source.frame(key,index,signal);
            if (signal.aborted) return;
            image = await createImageBitmap(blob);
          }
        } catch { /* No replacement or interpolation for a missing image. */ }
        if (!signal.aborted) {
          paintStory(card.firstChild,current[i],times[index],image);
          card.dataset.loaded = String(Boolean(image));
        }
        image?.close();
      }
    }
    // Read at most two JPEGs at once, only on the visible page.
    Promise.all([worker(),worker()]).then(() => {
      if (signal.aborted) return;
      save.disabled = false;
      save.onclick = () => {
        const title = join('Piper X 分镜',take.id.slice(0,8),camera.selectedOptions[0].textContent,
                           scope.selectedOptions[0].textContent,pageText);
        saveStory(cards.map(card=>card.firstChild), title, [take.id,key,scope.value||'all',page+1].join('-'), signal);
      };
    });
  }
  $('#storyOpen').onclick = () => {
    if (!take?.events.length) return;
    play(false);
    all = storyRows(take);
    if (!all.length) return;
    camera.selectedIndex = scope.selectedIndex = page = 0;
    scope.querySelector('[value=sample]').disabled = !all.some(r=>r.kind==='sample');
    dialog.showModal();
    paint();
  };
  camera.onchange = paint;
  scope.onchange = () => { page = 0; paint(); };
  prev.onclick = () => { page--; paint(); };
  next.onclick = () => { page++; paint(); };
  $('#storyClose').onclick = () => dialog.close();
  dialog.onclose = () => {
    if (dialog.open) return;
    batch?.abort();
    all = save.onclick = null;
    grid.replaceChildren();
  };
}
