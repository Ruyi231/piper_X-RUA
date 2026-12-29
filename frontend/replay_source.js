'use strict';

// One viewer, two read-only sources. A file:// page has no network fallback.
// In particular, never turn a name from a manifest into an arbitrary file URL.
const replaySource = (() => {
  const api = '/api/recordings';
  async function get(path, signal, binary = false, timeout = 12000) {
    const limit = AbortSignal.timeout(timeout);
    try {
      const response = await fetch(path, { signal: AbortSignal.any([signal, limit]), redirect: 'error', cache: 'no-store' });
      if (!response.ok) throw new Error(response.status === 404 ? '找不到录制文件' : `读取失败（${response.status}）`);
      return await (binary ? response.blob() : response.json());
    } catch (err) {
      if (limit.aborted) throw new Error('读取超时');
      if (err instanceof SyntaxError) throw new Error('录制数据格式异常');
      if (err instanceof TypeError) throw new Error('无法连接录制服务');
      throw err;
    }
  }
  if (location.protocol !== 'file:') return {
    catalogue: (signal) => get(api, signal),
    open(uid, signal) {
      const base = api + '/' + encodeURIComponent(uid);
      return {
        manifest: () => get(base, signal),
        frame: (id, n, cancel) => get(`${base}/frames/${id}/${n}`, cancel, true),
        video: id => get(base + '/video/' + id, signal, true, 120000),
        photo: (n, id) => `${base}/observations/${n}/${id}`,
        cloud: (n, cancel) => get(base + '/clouds/' + n, cancel),
        ply(link, n) { link.href = base + '/points/' + n; },
      };
    },
  };

  const camera = /^(head_overview|table_side|left_wrist|right_wrist)$/;
  const takes = new Map();
  const MiB = 1024**2;
  async function read(file, limit) {
    if (!file || file.size > limit) throw new Error('文件缺失或过大');
    try { return JSON.parse(await file.text()); }
    catch { throw new Error('文件内容损坏或已更改'); }
  }
  async function catalogue(signal, files) {
    const folders = new Map(), recordings = [];
    // Accept one take or a parent of takes. Ignore unrelated and deeper files.
    for (const file of files) {
      const parts = file.webkitRelativePath.split('/');
      if (parts.length !== 2 && parts.length !== 3) continue;
      const folder = parts.slice(0, -1).join('/');
      if (!folders.has(folder)) folders.set(folder, new Map());
      folders.get(folder).set(file.name, file);
    }
    takes.clear();
    for (const group of folders.values()) {
      if (!group.has('summary.json') || !group.has('manifest.json')) continue;
      const summary = await read(group.get('summary.json'), 8192).catch(() => null);
      signal.throwIfAborted();
      if (!/^[0-9a-f]{32}$/.test(summary?.id) || takes.has(summary.id) ||
          !['ready', 'limited', 'error'].includes(summary.status)) continue;
      takes.set(summary.id, group);
      recordings.push(summary);
    }
    recordings.sort((a,b) => Date.parse(b.started_at) - Date.parse(a.started_at));
    return { recordings };
  }

  function open(uid, signal) {
    const files = takes.get(uid);
    const indexes = new Map(), photos = new Map();
    signal.addEventListener('abort', () => photos.forEach(url => URL.revokeObjectURL(url)), { once: true });
    function video(id) {
      const file = files.get(id + '.avi');
      if (!camera.test(id) || !file) throw new Error('缺少视频文件');
      return file;
    }
    async function frame(id, n) {
      // Same 12-byte little-endian records as backend/recording_store.py.
      // Cache only the tiny indexes. Decode a single JPEG via an AVI slice.
      const avi = video(id), idx = files.get(id + '.idx');
      if (!idx || idx.size % 12 || idx.size > 12*60*900 || n*12 >= idx.size) throw new Error('缺少有效帧索引');
      if (!indexes.has(id)) indexes.set(id, idx.arrayBuffer().then(buf => new DataView(buf)));
      const table = await indexes.get(id);
      const offset = table.getUint32(n*12, true), length = table.getUint32(n*12+8, true);
      if (table.getUint32(n*12+4, true) || offset > 768*MiB || length < 4 || length > 2000000 ||
          offset+length > avi.size) throw new Error('帧索引越界');
      return avi.slice(offset, offset+length, 'image/jpeg');
    }
    function photo(n, id) {
      if (!camera.test(id) || !Number.isSafeInteger(n)) return null;
      const name = `snap-${n}-${id}.png`, file = files.get(name);
      if (!file || file.size > 4*MiB) return null;
      if (!photos.has(name)) photos.set(name, URL.createObjectURL(file.slice(0, file.size, 'image/png')));
      return photos.get(name);
    }
    function ply(link, n, points) {
      // As on the server, produce an ASCII XYZRGB file only when requested.
      link.href = '#';
      link.download = uid + '-' + n + '.ply';
      link.onclick = () => {
        const header = 'ply\nformat ascii 1.0\ncomment units mm\nelement vertex ' + points.length +
          '\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n';
        const rows = points.map(({ xyz }) => [...xyz.slice(0,3), ...[3,4,5].map(i =>
          Number.isFinite(xyz[i]) ? Math.max(0, Math.min(255, Math.trunc(xyz[i]))) : 144)].join(' '));
        const url = URL.createObjectURL(new Blob([header, rows.join('\n'), '\n'], { type: 'application/octet-stream' }));
        link.href = url;
        setTimeout(() => URL.revokeObjectURL(url), 10000);
      };
    }
    return { frame, video, photo, ply,
      manifest: async () => {
        const data = await read(files.get('manifest.json'), 128*MiB);
        if (data?.version !== 1) throw new Error('不支持的录像格式');
        return data;
      },
      cloud: n => read(files.get('cloud-' + n + '.json'), 4*MiB),
    };
  }
  return { local: true, catalogue, open };
})();
