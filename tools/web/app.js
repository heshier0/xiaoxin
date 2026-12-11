(() => {
  'use strict';
  const $ = (id) => document.getElementById(id);
  const els = Object.fromEntries(['robot-host', 'api-port', 'ros-port', 'connect', 'topic-map', 'topic-costmap', 'map-folder', 'open-map-folder', 'sync-map', 'change-map', 'points-file', 'save-pgm', 'save-yaml', 'edit-mode', 'undo', 'brush', 'brush-size', 'points', 'rename', 'delete', 'save-points', 'teach', 'set-pose', 'check', 'navigate', 'queue', 'home', 'cancel', 'start-mapping', 'update-mapping', 'save-map', 'connection-status', 'pose-status', 'laser-status', 'depth-status', 'battery-status', 'nav-status', 'fit', 'zoom-in', 'zoom-out', 'map-status', 'map'].map((id) => [id, $(id)]));
  const base = document.createElement('canvas');
  const baseCtx = base.getContext('2d', { willReadFrequently: true });
  const ctx = els.map.getContext('2d');
  const workspaceKey = 'workspace';
  const state = {
    raster: null, width: 0, height: 0, resolution: 0.05, origin: [0, 0, 0], imageName: '', mapName: 'map',
    points: [], selected: -1, robotPose: null, laserPoints: [], path: [], history: [], edit: false, relocate: false,
    view: { scale: 1, x: 0, y: 0 }, socket: null, topic: '/map', fragments: new Map(), drag: null,
  };
  let dpr = 1, workspaceDbPromise, workspaceSaveTimer;

  const installedRosPort = document.querySelector('meta[name="robot-rosbridge-port"]')?.content;
  const hostedByRobot = /^\d+$/.test(installedRosPort || '');
  if (hostedByRobot) {
    els['robot-host'].value = location.hostname;
    els['api-port'].value = location.port || (location.protocol === 'https:' ? '443' : '80');
    els['ros-port'].value = installedRosPort;
  } else {
    els['robot-host'].value = localStorage.getItem('map-editor-host') || '192.168.42.1';
  }
  const host = () => els['robot-host'].value.trim();
  const apiBase = () => `http://${host()}:${els['api-port'].value.trim() || '2333'}`;
  const rosUrl = () => `ws://${host()}:${els['ros-port'].value.trim() || '9091'}`;
  const setStatus = (text) => { els['map-status'].textContent = text; };
  const finite = (value, fallback = 0) => Number.isFinite(Number(value)) ? Number(value) : fallback;

  function workspaceDb() {
    if (workspaceDbPromise) return workspaceDbPromise;
    if (!globalThis.indexedDB) return Promise.resolve(null);
    workspaceDbPromise = new Promise((resolve) => { let request; try { request = indexedDB.open('map-editor-web', 1); } catch (_) { resolve(null); return; } request.onupgradeneeded = () => request.result.createObjectStore('workspace'); request.onsuccess = () => resolve(request.result); request.onerror = () => resolve(null); });
    return workspaceDbPromise;
  }
  async function saveWorkspace() {
    if (!state.raster) return;
    const db = await workspaceDb(); if (!db) return;
    const tx = db.transaction('workspace', 'readwrite');
    tx.objectStore('workspace').put({ width: state.width, height: state.height, resolution: state.resolution, origin: state.origin, imageName: state.imageName, mapName: state.mapName, raster: state.raster, points: state.points }, workspaceKey);
  }
  function scheduleWorkspaceSave() { clearTimeout(workspaceSaveTimer); workspaceSaveTimer = setTimeout(() => saveWorkspace().catch(() => {}), 300); }
  async function restoreWorkspace() {
    const db = await workspaceDb(); if (!db) return;
    const record = await new Promise((resolve) => { const request = db.transaction('workspace').objectStore('workspace').get(workspaceKey); request.onsuccess = () => resolve(request.result); request.onerror = () => resolve(null); });
    if (!record || !record.width || !record.height || !record.raster) return;
    state.resolution = finite(record.resolution, .05); state.origin = Array.isArray(record.origin) ? record.origin.map((value) => finite(value)) : [0, 0, 0]; state.imageName = record.imageName || ''; state.mapName = record.mapName || 'map'; state.points = Array.isArray(record.points) ? record.points : [];
    setRaster(record.width, record.height, new Uint8ClampedArray(record.raster), true); renderPoints(); setStatus(`已恢复本地地图：${state.mapName}`);
  }

  function resize() {
    const rect = els.map.getBoundingClientRect(); dpr = window.devicePixelRatio || 1;
    els.map.width = Math.max(1, Math.round(rect.width * dpr)); els.map.height = Math.max(1, Math.round(rect.height * dpr)); render();
  }
  new ResizeObserver(resize).observe(els.map); window.addEventListener('resize', resize);

  function syncBase() {
    if (!state.raster) return;
    base.width = state.width; base.height = state.height;
    const image = baseCtx.createImageData(state.width, state.height);
    for (let i = 0; i < state.raster.length; i++) { const p = i * 4; const g = state.raster[i]; image.data[p] = image.data[p + 1] = image.data[p + 2] = g; image.data[p + 3] = 255; }
    baseCtx.putImageData(image, 0, 0);
  }
  function setRaster(width, height, raster, fitView = true) {
    if (!width || !height || raster.length !== width * height) throw new Error('无效的地图图像');
    state.width = width; state.height = height; state.raster = raster; syncBase(); if (fitView) fit(); render();
  }
  function fit() {
    if (!state.raster) return;
    const r = els.map.getBoundingClientRect(); state.view.scale = Math.max(0.05, Math.min((r.width - 30) / state.width, (r.height - 30) / state.height));
    state.view.x = (r.width - state.width * state.view.scale) / 2; state.view.y = (r.height - state.height * state.view.scale) / 2; render();
  }
  function worldToScreen(x, y) { return { x: state.view.x + ((x - state.origin[0]) / state.resolution) * state.view.scale, y: state.view.y + (state.height - (y - state.origin[1]) / state.resolution) * state.view.scale }; }
  function screenToWorld(x, y) { const px = (x - state.view.x) / state.view.scale; const py = (y - state.view.y) / state.view.scale; return { x: state.origin[0] + px * state.resolution, y: state.origin[1] + (state.height - py) * state.resolution, px, py }; }
  function scanToMap(scan, pose) {
    if (!pose || !Array.isArray(scan.ranges) || finite(scan.age, Infinity) > 1) return [];
    const points = [], yaw = pose.theta, laserX = pose.x + .29374 * Math.cos(yaw) + .003 * Math.sin(yaw), laserY = pose.y + .29374 * Math.sin(yaw) - .003 * Math.cos(yaw);
    for (let i = 0; i < scan.ranges.length; i++) { const range = Number(scan.ranges[i]); if (!Number.isFinite(range) || range <= .01 || range >= 50) continue; const angle = -(finite(scan.angle_min) + i * finite(scan.angle_increment)) + yaw; points.push({ x: laserX + range * Math.cos(angle), y: laserY + range * Math.sin(angle) }); }
    return points;
  }
  function formatDepthStatus(payload) {
    const age = Number.isFinite(Number(payload.status_age)) ? `${Number(payload.status_age).toFixed(1)}s` : '--';
    if (payload.state === 'ready') return { text: `Depth: Ready (${age})`, className: 'depth-ready' };
    if (payload.state === 'false_obstacle') return { text: 'Depth: False Obstacle', className: 'depth-warning' };
    if (payload.state === 'stale') return { text: `Depth: Stale (${age})`, className: 'depth-error' };
    return { text: `Depth: Not Ready (${age})`, className: 'depth-error' };
  }
  function applyDepthStatus(payload) {
    const display = formatDepthStatus(payload), detail = ['pipeline_ready', 'input_hz', 'output_hz', 'output_points', 'front_corridor_points', 'reason'].filter((key) => key in payload).map((key) => `${key}=${payload[key]}`).join(' | ');
    els['depth-status'].textContent = display.text; els['depth-status'].className = display.className; els['depth-status'].title = detail;
  }
  function formatBattery(payload) {
    const percentage = Number(payload.percentage); if (!Number.isFinite(percentage)) return { text: '电量: --', className: '' };
    const level = Math.round(Math.max(0, Math.min(100, percentage))), voltage = Number(payload.voltage), charging = Number(payload.power_supply_status) === 1;
    return { text: `电量: ${level}%${Number.isFinite(voltage) ? ` · ${voltage.toFixed(2)}V` : ''}${charging ? '（充电中）' : ''}`, className: level <= 20 ? 'battery-low' : charging ? 'battery-charging' : 'battery-normal' };
  }
  function applyBattery(payload) {
    const display = formatBattery(payload), detail = ['current', 'temperature'].filter((key) => Number.isFinite(Number(payload[key]))).map((key) => `${key}=${Number(payload[key]).toFixed(2)}`).join(' | ');
    els['battery-status'].textContent = display.text; els['battery-status'].className = display.className; els['battery-status'].title = detail;
  }
  function drawArrow(x, y, theta, color, label = '') {
    const p = worldToScreen(x, y), s = Math.max(7, Math.min(14, state.view.scale * 7));
    ctx.save(); ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = 2; ctx.globalAlpha = .8;
    ctx.beginPath(); ctx.arc(p.x, p.y, s * .5, 0, Math.PI * 2); ctx.fill(); const ex = p.x + Math.cos(theta) * s * 2.3, ey = p.y - Math.sin(theta) * s * 2.3;
    ctx.globalAlpha = 1; ctx.beginPath(); ctx.moveTo(p.x, p.y); ctx.lineTo(ex, ey); ctx.stroke(); ctx.beginPath(); ctx.moveTo(ex, ey); ctx.lineTo(ex - Math.cos(theta - .5) * s, ey + Math.sin(theta - .5) * s); ctx.lineTo(ex - Math.cos(theta + .5) * s, ey + Math.sin(theta + .5) * s); ctx.closePath(); ctx.fill();
    if (label) { ctx.font = '13px system-ui'; ctx.lineWidth = 3; ctx.strokeStyle = 'white'; ctx.strokeText(label, p.x + s, p.y - s,); ctx.fillStyle = color; ctx.fillText(label, p.x + s, p.y - s); } ctx.restore();
  }
  function render() {
    const rect = els.map.getBoundingClientRect(); ctx.setTransform(dpr, 0, 0, dpr, 0, 0); ctx.clearRect(0, 0, rect.width, rect.height); ctx.fillStyle = '#9ca3af'; ctx.fillRect(0, 0, rect.width, rect.height);
    if (!state.raster) return;
    ctx.imageSmoothingEnabled = false; ctx.drawImage(base, state.view.x, state.view.y, state.width * state.view.scale, state.height * state.view.scale);
    if (state.laserPoints.length) { ctx.save(); ctx.fillStyle = 'rgba(239,68,68,.82)'; const size = Math.max(2, Math.min(4, state.view.scale * 2)); for (const point of state.laserPoints) { const p = worldToScreen(point.x, point.y); ctx.fillRect(p.x - size / 2, p.y - size / 2, size, size); } ctx.restore(); }
    if (state.path.length > 1) { ctx.save(); ctx.strokeStyle = 'rgba(37,99,235,.75)'; ctx.lineWidth = 2; ctx.beginPath(); state.path.forEach((point, index) => { const p = worldToScreen(point.x, point.y); index ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y); }); ctx.stroke(); ctx.restore(); }
    state.points.forEach((point, index) => drawArrow(point.x, point.y, point.theta, point.reachable === false ? '#64748b' : index === state.selected ? '#dc2626' : '#059669', point.tag));
    if (state.robotPose) drawArrow(state.robotPose.x, state.robotPose.y, state.robotPose.theta, '#2563eb', '机器人');
    if (state.drag?.type === 'sample') drawArrow(state.drag.world.x, state.drag.world.y, state.drag.theta, state.relocate ? '#2563eb' : '#10b981', state.relocate ? '重定位' : '新工位');
  }
  function renderPoints() { els.points.replaceChildren(...state.points.map((point, index) => { const li = document.createElement('li'); li.textContent = `${point.tag}: (${point.x.toFixed(2)}, ${point.y.toFixed(2)}, ${point.theta.toFixed(2)})${point.reachable === false ? ' [不可达]' : ''}`; li.className = `${index === state.selected ? 'selected ' : ''}${point.reachable === false ? 'unreachable' : ''}`; li.onclick = () => { state.selected = index; renderPoints(); render(); }; return li; })); }
  function nextTag() { let n = 0; const tags = new Set(state.points.map((p) => p.tag)); while (tags.has(`tag_${n}`)) n++; return `tag_${n}`; }
  function selectedPoint() { return state.points[state.selected] || null; }
  function mapFilename(extension) { return `${state.mapName || 'map'}${extension}`; }
  function download(name, data, type) { const blob = new Blob([data], { type }); const url = URL.createObjectURL(blob); const a = document.createElement('a'); a.href = url; a.download = name; a.click(); setTimeout(() => URL.revokeObjectURL(url), 1000); }

  function parseYaml(text) {
    const cfg = {}; for (const raw of text.split(/\r?\n/)) { const line = raw.replace(/#.*/, '').trim(); const match = /^([\w-]+):\s*(.*?)\s*$/.exec(line); if (!match) continue; const [, key, value] = match; cfg[key] = value.replace(/^['"]|['"]$/g, ''); }
    const origin = (cfg.origin || '[0, 0, 0]').replace(/[\[\]]/g, '').split(',').map((v) => finite(v)); return { image: cfg.image || '', resolution: finite(cfg.resolution, .05), origin: [origin[0] || 0, origin[1] || 0, origin[2] || 0], negate: Number(cfg.negate || 0) ? 1 : 0 };
  }
  function pgmTokens(bytes) { let i = 0; const token = () => { while (i < bytes.length && /\s/.test(String.fromCharCode(bytes[i]))) i++; if (bytes[i] === 35) { while (i < bytes.length && bytes[i++] !== 10); return token(); } const start = i; while (i < bytes.length && !/\s/.test(String.fromCharCode(bytes[i]))) i++; return new TextDecoder().decode(bytes.slice(start, i)); }; const magic = token(), width = Number(token()), height = Number(token()), max = Number(token()); const separator = i; if (bytes[i] === 13 && bytes[i + 1] === 10) i += 2; else if (i < bytes.length) i++; return { magic, width, height, max, dataAt: magic === 'P5' ? i : separator }; }
  function parsePgm(bytes) { const h = pgmTokens(bytes); if (!['P2', 'P5'].includes(h.magic) || !h.width || !h.height || h.max > 255) throw new Error('仅支持 8 位 P2/P5 PGM'); const count = h.width * h.height; let data; if (h.magic === 'P5') { if (bytes.length - h.dataAt < count) throw new Error('PGM 像素数据不完整'); data = new Uint8ClampedArray(bytes.slice(h.dataAt, h.dataAt + count)); } else { const text = new TextDecoder().decode(bytes.slice(h.dataAt)); const values = text.replace(/#.*/g, '').trim().split(/\s+/).map(Number); if (values.length < count) throw new Error('PGM 像素数据不完整'); data = Uint8ClampedArray.from(values.slice(0, count), (v) => Math.round(v * 255 / h.max)); } return { width: h.width, height: h.height, data }; }
  function pgmBytes() { const header = new TextEncoder().encode(`P5\n# MapEditor Web\n${state.width} ${state.height}\n255\n`); const out = new Uint8Array(header.length + state.raster.length); out.set(header); out.set(state.raster, header.length); return out; }
  function setMapMeta(cfg, name) { state.resolution = cfg.resolution; state.origin = cfg.origin; state.imageName = cfg.image; if (name) state.mapName = name.replace(/\.(yaml|yml)$/i, ''); }

  async function loadMapFiles(files) {
    const all = [...files], yamlFiles = all.filter((f) => /\.ya?ml$/i.test(f.name)), pgmFiles = all.filter((f) => /\.pgm$/i.test(f.name));
    if (!yamlFiles.length) throw new Error('所选目录中没有 YAML 地图文件');
    let yamlFile = yamlFiles[0];
    if (yamlFiles.length > 1) { const names = yamlFiles.map((file) => file.name).join(', '), selected = prompt(`请选择地图 YAML 文件：\n${names}`, yamlFile.name); yamlFile = yamlFiles.find((file) => file.name === selected) || yamlFile; }
    let cfg = null; if (yamlFile) { cfg = parseYaml(await yamlFile.text()); setMapMeta(cfg, yamlFile.name); }
    const imageName = cfg.image.split(/[\\/]/).pop(), pgmFile = pgmFiles.find((file) => file.name === imageName || (file.webkitRelativePath && file.webkitRelativePath.endsWith(cfg.image)));
    if (!pgmFile) throw new Error(`${yamlFile.name} 对应的 ${cfg.image} 不在所选目录中`);
    const pgm = parsePgm(new Uint8Array(await pgmFile.arrayBuffer())); setRaster(pgm.width, pgm.height, pgm.data);
    const pointsFile = all.find((file) => file.name === `${state.mapName}.json`);
    if (pointsFile) await loadPoints(pointsFile);
    setStatus(`已加载地图：${yamlFile.name} + ${pgmFile.name}${pointsFile ? ' + 工位' : ''}`); scheduleWorkspaceSave();
  }
  async function syncRobotMap() {
    const response = await fetch(`${apiBase()}/map_files`, {cache: 'no-store'}); if (!response.ok) throw new Error(`地图清单 HTTP ${response.status}`);
    const maps = (await response.json()).maps || []; if (!maps.length) throw new Error('机器人地图目录没有可同步的 YAML 地图');
    const defaultMap = maps.find((item) => item.name === state.mapName) || maps[0];
    const selected = prompt(`选择要同步的地图：\n${maps.map((item) => item.name).join(', ')}`, defaultMap.name); const map = maps.find((item) => item.name === selected) || defaultMap;
    setStatus(`正在同步 ${map.name}…`);
    const files = await Promise.all(map.files.map(async (name) => { const result = await fetch(`${apiBase()}/map_files/${encodeURIComponent(name)}`); if (!result.ok) throw new Error(`${name} 下载失败 (HTTP ${result.status})`); return new File([await result.blob()], name); }));
    if (globalThis.showDirectoryPicker) { const directory = await showDirectoryPicker({mode: 'readwrite'}); for (const file of files) { const target = await directory.getFileHandle(file.name, {create: true}); const writer = await target.createWritable(); await writer.write(file); await writer.close(); } } else { files.forEach((file) => download(file.name, file, 'application/octet-stream')); }
    await loadMapFiles(files); setStatus(`已同步 ${map.name}：${files.map((file) => file.name).join(', ')}`);
  }
  async function loadPoints(file) { const data = JSON.parse(await file.text()); if (!Array.isArray(data.points)) throw new Error('JSON 中缺少 points 数组'); state.points = data.points.map((p) => ({ tag: String(p.tag || ''), x: finite(p.x), y: finite(p.y), theta: finite(p.theta), reachable: p.reachable !== false })); state.selected = -1; renderPoints(); render(); setStatus(`已加载 ${state.points.length} 个工位`); scheduleWorkspaceSave(); }
  function savePoints() { download(mapFilename('.json'), JSON.stringify({ timestamp: new Date().toISOString(), points: state.points }, null, 2), 'application/json'); }
  function saveYaml() { if (!state.raster) return setStatus('请先加载地图'); download(mapFilename('.yaml'), `image: ${mapFilename('.pgm')}\nresolution: ${state.resolution.toFixed(6)}\norigin: [${state.origin.join(', ') }]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n`, 'text/yaml'); }
  function pushHistory() { if (!state.raster) return; state.history.push(state.raster.slice()); if (state.history.length > 20) state.history.shift(); }
  function paintAt(screen) { const p = screenToWorld(screen.x, screen.y), radius = Math.max(1, Math.min(50, finite(els['brush-size'].value, 5))); const x0 = Math.round(p.px), y0 = Math.round(p.py), value = els.brush.value === 'erase' ? 255 : 0; for (let y = y0 - radius; y <= y0 + radius; y++) for (let x = x0 - radius; x <= x0 + radius; x++) if (x >= 0 && y >= 0 && x < state.width && y < state.height && (x - x0) ** 2 + (y - y0) ** 2 <= radius ** 2) state.raster[y * state.width + x] = value; syncBase(); render(); }
  function pointAt(screen) { let candidate = -1, best = 16; state.points.forEach((point, index) => { const p = worldToScreen(point.x, point.y), distance = Math.hypot(p.x - screen.x, p.y - screen.y); if (distance < best) { candidate = index; best = distance; } }); return candidate; }
  function pointer(event) { const r = els.map.getBoundingClientRect(); return { x: event.clientX - r.left, y: event.clientY - r.top }; }

  els.map.addEventListener('contextmenu', (e) => e.preventDefault());
  els.map.addEventListener('pointerdown', (event) => {
    if (!state.raster) return; const p = pointer(event); els.map.setPointerCapture(event.pointerId);
    if (state.edit && event.button === 0) { pushHistory(); state.drag = { type: 'paint' }; paintAt(p); return; }
    if (event.button === 2) { state.drag = { type: 'sample', world: screenToWorld(p.x, p.y), theta: 0 }; render(); return; }
    if (event.button !== 0) return; const hit = pointAt(p); state.drag = hit >= 0 ? { type: 'point', index: hit } : { type: 'pan', x: p.x, y: p.y }; if (hit >= 0) { state.selected = hit; renderPoints(); } render();
  });
  els.map.addEventListener('pointermove', (event) => { if (!state.drag) return; const p = pointer(event); if (state.drag.type === 'paint') paintAt(p); else if (state.drag.type === 'pan') { state.view.x += p.x - state.drag.x; state.view.y += p.y - state.drag.y; state.drag.x = p.x; state.drag.y = p.y; render(); } else if (state.drag.type === 'point') { const w = screenToWorld(p.x, p.y); Object.assign(state.points[state.drag.index], { x: w.x, y: w.y, reachable: true }); renderPoints(); render(); } else if (state.drag.type === 'sample') { state.drag.theta = Math.atan2(state.drag.world.y - screenToWorld(p.x, p.y).y, screenToWorld(p.x, p.y).x - state.drag.world.x); render(); } });
  els.map.addEventListener('pointerup', async (event) => { if (!state.drag) return; const drag = state.drag; state.drag = null; if (drag.type === 'sample') { if (state.relocate) { await robotApi('/set_initial_pose', { pose: { x: drag.world.x, y: drag.world.y, theta: drag.theta } }); state.relocate = false; els['set-pose'].classList.remove('active'); } else { state.points.push({ tag: nextTag(), x: drag.world.x, y: drag.world.y, theta: drag.theta, reachable: true }); state.selected = state.points.length - 1; renderPoints(); } } if (drag.type !== 'pan') scheduleWorkspaceSave(); render(); });
  els.map.addEventListener('wheel', (event) => { if (!state.raster) return; event.preventDefault(); const p = pointer(event), old = state.view.scale, factor = event.deltaY < 0 ? 1.2 : 1 / 1.2, next = Math.min(8, Math.max(.04, old * factor)); state.view.x = p.x - (p.x - state.view.x) / old * next; state.view.y = p.y - (p.y - state.view.y) / old * next; state.view.scale = next; render(); }, { passive: false });

  async function robotApi(path, payload) { try { const response = await fetch(`${apiBase()}${path}`, { method: payload === undefined ? 'GET' : 'POST', headers: payload === undefined ? {} : { 'Content-Type': 'application/json' }, body: payload === undefined ? undefined : JSON.stringify(payload) }); const result = await response.json().catch(() => ({})); if (!response.ok || result.error) throw new Error(result.error || `HTTP ${response.status}`); setStatus(`${path}：${result.status || '成功'}`); return result; } catch (error) { setStatus(`${path} 失败：${error.message}`); throw error; } }
  function sendRos(message) { if (state.socket?.readyState === WebSocket.OPEN) state.socket.send(JSON.stringify(message)); }
  function subscribe(topic) { if (state.topic !== topic) sendRos({ op: 'unsubscribe', topic: state.topic }); state.topic = topic; sendRos({ op: 'subscribe', topic, type: 'nav_msgs/OccupancyGrid', throttle_rate: 1000, queue_length: 1, fragment_size: 100000000 }); }
  function connectRos() { localStorage.setItem('map-editor-host', host()); globalThis.sessionStorage?.setItem('map-editor-connected', '1'); state.socket?.close(); els['connection-status'].textContent = `连接 ${rosUrl()}…`; const socket = state.socket = new WebSocket(rosUrl()); socket.onopen = () => { els['connection-status'].textContent = '实时地图已连接'; sendRos({ op: 'advertise', topic: '/cmd_vel', type: 'geometry_msgs/Twist' }); subscribe(state.topic); sendRos({ op: 'subscribe', topic: '/battery_state', type: 'sensor_msgs/BatteryState', throttle_rate: 1000, queue_length: 1 }); }; socket.onerror = () => { els['connection-status'].textContent = '实时地图连接失败'; }; socket.onclose = () => { if (state.socket === socket) els['connection-status'].textContent = '实时地图已断开'; }; socket.onmessage = (event) => { try { const message = JSON.parse(event.data); if (message.op === 'fragment') { const id = message.id; const parts = state.fragments.get(id) || Array(message.total).fill(''); parts[message.num] = message.data; state.fragments.set(id, parts); if (parts.every(Boolean)) { state.fragments.delete(id); handleRos(JSON.parse(parts.join(''))); } } else handleRos(message); } catch (_) { /* 忽略格式错误的 rosbridge 消息。 */ } }; }
  function handleRos(message) { if (message.op !== 'publish' || !message.msg) return; if (message.topic === '/battery_state') return applyBattery(message.msg); if (message.topic !== state.topic) return; const { info, data } = message.msg; if (!info || !Array.isArray(data) || !info.width || !info.height) return; state.resolution = finite(info.resolution, .05); const pos = info.origin?.position || {}; state.origin = [finite(pos.x), finite(pos.y), finite(pos.z)]; const raster = new Uint8ClampedArray(info.width * info.height); for (let y = 0; y < info.height; y++) for (let x = 0; x < info.width; x++) { const occupied = data[y * info.width + x]; raster[(info.height - 1 - y) * info.width + x] = occupied === -1 ? 128 : occupied === 0 ? 255 : Math.max(0, Math.round(255 * (100 - occupied) / 100)); } setRaster(info.width, info.height, raster, !state.raster); setStatus(`实时 ${state.topic}：${info.width} × ${info.height}`); }
  let scanPolling = false;
  async function pollLaser() { if (scanPolling || !host()) return; scanPolling = true; try { const response = await fetch(`${apiBase()}/current_scan`, {cache: 'no-store'}); if (!response.ok) throw new Error(`HTTP ${response.status}`); state.laserPoints = scanToMap(await response.json(), state.robotPose); els['laser-status'].textContent = state.robotPose ? `激光: ${state.laserPoints.length} 点` : '激光: 等待机器人位姿'; render(); } catch (error) { state.laserPoints = []; els['laser-status'].textContent = `激光: ${error.message}`; render(); } finally { scanPolling = false; } }
  async function pollDepth() { try { const response = await fetch(`${apiBase()}/depth_obstacle_status`, {cache: 'no-store'}); if (!response.ok) throw new Error(`HTTP ${response.status}`); applyDepthStatus(await response.json()); } catch (error) { els['depth-status'].textContent = `Depth: ${error.message}`; els['depth-status'].className = 'depth-error'; els['depth-status'].title = '无法读取深度相机状态'; } }
  async function pollRobot() { if (!host()) return; pollDepth(); try { const pose = await robotApi('/current_pose'); if (pose.localized && pose.pose) { state.robotPose = { x: finite(pose.pose.x), y: finite(pose.pose.y), theta: finite(pose.pose.theta) }; els['pose-status'].textContent = `坐标: ${state.robotPose.x.toFixed(2)}, ${state.robotPose.y.toFixed(2)}, ${state.robotPose.theta.toFixed(2)}`; } else { state.robotPose = null; els['pose-status'].textContent = `定位不可用: ${pose.reason || '等待定位'}`; } render(); } catch (_) {} try { const nav = await robotApi('/nav_state'); els['nav-status'].textContent = `状态: ${nav.state || '--'}`; } catch (_) {} }

  els['open-map-folder'].onclick = () => els['map-folder'].click();
  els['map-folder'].onchange = () => { loadMapFiles(els['map-folder'].files).catch((e) => setStatus(`读取地图失败：${e.message}`)); els['map-folder'].value = ''; };
  els['sync-map'].onclick = () => syncRobotMap().catch((error) => setStatus(`同步地图失败：${error.message}`));
  els['points-file'].onchange = () => { const file = els['points-file'].files[0]; if (file) loadPoints(file).catch((e) => setStatus(`读取点位失败：${e.message}`)); };
  els.connect.onclick = connectRos; els['topic-map'].onclick = () => subscribe('/map'); els['topic-costmap'].onclick = () => subscribe('/global_costmap/costmap'); els.fit.onclick = fit; els['zoom-in'].onclick = () => { state.view.scale *= 1.2; render(); }; els['zoom-out'].onclick = () => { state.view.scale /= 1.2; render(); };
  els['save-pgm'].onclick = () => state.raster ? download(mapFilename('.pgm'), pgmBytes(), 'image/x-portable-graymap') : setStatus('请先加载地图'); els['save-yaml'].onclick = saveYaml; els['save-points'].onclick = savePoints;
  els['edit-mode'].onclick = () => { state.edit = !state.edit; els['edit-mode'].classList.toggle('active', state.edit); els['edit-mode'].textContent = `像素编辑：${state.edit ? '开' : '关'}`; els.map.classList.toggle('editing', state.edit); };
  els.undo.onclick = () => { const old = state.history.pop(); if (old) { state.raster = old; syncBase(); scheduleWorkspaceSave(); render(); } };
  els.rename.onclick = () => { const point = selectedPoint(); if (!point) return setStatus('请先选择工位'); const tag = prompt('新的工位名称', point.tag); if (tag?.trim()) { point.tag = tag.trim(); renderPoints(); scheduleWorkspaceSave(); render(); } };
  els.delete.onclick = () => { if (state.selected < 0) return setStatus('请先选择工位'); state.points.splice(state.selected, 1); state.selected = -1; renderPoints(); scheduleWorkspaceSave(); render(); };
  els.teach.onclick = async () => { try { const pose = state.robotPose || (await robotApi('/current_pose')).pose; if (!pose) throw new Error('尚未获取到机器人位姿'); state.points.push({ tag: nextTag(), x: finite(pose.x), y: finite(pose.y), theta: finite(pose.theta), reachable: true }); state.selected = state.points.length - 1; renderPoints(); scheduleWorkspaceSave(); render(); } catch (e) { setStatus(`示教失败：${e.message}`); } };
  els['set-pose'].onclick = () => { state.relocate = !state.relocate; els['set-pose'].classList.toggle('active', state.relocate); setStatus(state.relocate ? '请在地图上右键按住并拖动以设定初始位姿' : '已退出重定位'); };
  els.navigate.onclick = async () => { const p = selectedPoint(); if (p) await robotApi('/navigate_to_pose', { pose: p }); else setStatus('请先选择工位'); };
  els.queue.onclick = async () => { const queue = state.points.filter((p) => p.tag !== 'tag_0'); const home = state.points.find((p) => p.tag === 'tag_0'); if (!queue.length) return setStatus('没有可执行的队列工位'); await robotApi('/follow_waypoints', { pose: queue, ...(home ? { home_pose: home } : {}) }); };
  els.home.onclick = async () => { const p = state.points.find((point) => point.tag === 'tag_0'); if (p) await robotApi('/go_home', { pose: p }); else setStatus('未找到 tag_0 充电点'); };
  els.cancel.onclick = () => robotApi('/cancel_navigation', {}); els['start-mapping'].onclick = () => robotApi('/start_mapping', {}); els['update-mapping'].onclick = () => robotApi('/update_mapping', { map_name: state.mapName }); els['save-map'].onclick = () => robotApi('/save_map', { map_name: state.mapName }); els['change-map'].onclick = () => robotApi('/change_map', { map_name: state.mapName });
  els.check.onclick = async () => { const home = state.points.find((p) => p.tag === 'tag_0'); for (const point of state.points) { try { const result = await robotApi('/check_reachability', { pose: point, ...(home ? { start_pose: home } : {}) }); point.reachable = result.reachable === true; if (Array.isArray(result.path)) state.path = result.path; } catch (_) { point.reachable = false; } renderPoints(); render(); } setStatus('工位可达性检查完成'); };
  window.addEventListener('keydown', (event) => { if (event.repeat || /INPUT|SELECT/.test(document.activeElement.tagName)) return; const twist = { w: [0.2, 0], ArrowUp: [0.2, 0], s: [-0.2, 0], ArrowDown: [-0.2, 0], a: [0, 0.3], ArrowLeft: [0, 0.3], d: [0, -0.3], ArrowRight: [0, -0.3] }[event.key]; if (twist) { event.preventDefault(); sendRos({ op: 'publish', topic: '/cmd_vel', msg: { linear: { x: twist[0], y: 0, z: 0 }, angular: { x: 0, y: 0, z: twist[1] } } }); } });
  window.addEventListener('keyup', (event) => { if (['w', 's', 'a', 'd', 'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'].includes(event.key)) sendRos({ op: 'publish', topic: '/cmd_vel', msg: { linear: { x: 0, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } } }); });
  window.addEventListener('blur', () => sendRos({ op: 'publish', topic: '/cmd_vel', msg: { linear: { x: 0, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } } }));

  // ponytail: browser self-test only covers portable PGM parsing; add integration tests only with a stable robot simulator.
  if (new URLSearchParams(location.search).has('self-test')) { const p2 = parsePgm(new TextEncoder().encode('P2\n2 1\n255\n0 255\n')); const header = new TextEncoder().encode('P5\n2 1\n255\n'), p5 = parsePgm(Uint8Array.from([...header, 10, 255])), scan = scanToMap({age: 0, angle_min: 0, angle_increment: 0, ranges: [null, 1]}, {x: 0, y: 0, theta: 0}), depth = formatDepthStatus({state: 'ready', status_age: .5}), battery = formatBattery({percentage: 42, voltage: 25.6}); if (!(p2.width === 2 && p2.data[0] === 0 && p2.data[1] === 255 && p5.data[0] === 10 && p5.data[1] === 255 && scan.length === 1 && Math.abs(scan[0].x - 1.29374) < 1e-6 && depth.text === 'Depth: Ready (0.5s)' && battery.text === '电量: 42% · 25.60V')) throw new Error('web editor self-test failed'); setStatus('PGM、激光、Depth 与电量自检通过'); }
  setInterval(pollRobot, 1000); setInterval(pollLaser, 200); (async () => { resize(); await restoreWorkspace(); if (hostedByRobot || globalThis.sessionStorage?.getItem('map-editor-connected') === '1') connectRos(); })();
})();
