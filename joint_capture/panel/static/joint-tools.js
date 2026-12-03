const jointTools = (() => {
  const form = document.getElementById('hikSettings');
  const apply = document.getElementById('applyHikSettings');
  const badge = document.getElementById('hikSettingsBadge');
  const feedback = document.getElementById('hikSettingsFeedback');
  const actualText = document.getElementById('hikSettingsActual');
  const fields = Array.from(form.elements).filter(field => field.name);
  const initialLimits = new Map(fields.map(field => [field.name, [field.min, field.max]]));
  let dirty = false;
  let camera = {};
  let locked = true;

  function renderHik(state, recording, controlBusy) {
    camera = state.hik_controls || {};
    locked = !token || controlBusy || Boolean(recording.busy || camera.applying) || state.status === 'stale';
    for (const field of fields) {
      const name = field.name;
      if (!dirty && camera.requested?.[name] !== undefined) field.value = camera.requested[name];
      if (initialLimits.get(name)[0] !== undefined) {
        const [min, max] = initialLimits.get(name).map(Number);
        field.min = camera.limits?.[name] ? Math.max(min, camera.limits[name][0]) : min;
        field.max = camera.limits?.[name] ? Math.min(max, camera.limits[name][1]) : max;
      }
      field.disabled = locked || (name === 'ExposureTime' && form.elements.ExposureAutoMode.value !== '0') ||
        (name.startsWith('AutoExposureTime') && form.elements.ExposureAutoMode.value !== '2') ||
        (name === 'Gain' && form.elements.GainAuto.value !== '0');
    }
    apply.disabled = locked || !dirty;
    const actual = camera.actual || {};
    badge.textContent = camera.applying ? '正在应用' : dirty ? '尚未应用' :
      Object.keys(actual).length ? '已读回' : '等待读回';
    badge.className = 'badge ' + (dirty ? 'warn' : Object.keys(actual).length ? 'ok' : '');
    const readback = [];
    if (Number.isFinite(actual.ExposureTime)) readback.push(`曝光 ${actual.ExposureTime.toFixed(0)} µs`);
    if (Number.isFinite(actual.Gain)) readback.push(`增益 ${actual.Gain.toFixed(2)} dB`);
    if (Number.isFinite(actual.Gamma)) readback.push(`Gamma ${actual.Gamma.toFixed(2)}`);
    if (Number.isFinite(actual.image_scale)) readback.push(`缩放 ${actual.image_scale.toFixed(2)}×`);
    actualText.textContent = readback.length ? '启动时读回 · ' + readback.join(' · ') : '';
    feedback.textContent = camera.message || (camera.failed?.length ? '相机拒绝设置 ' + camera.failed.join('、') : '');
    feedback.classList.toggle('warn', Boolean(camera.failed?.length || camera.message?.includes('失败') ||
      camera.message?.includes('未接受')));
  }

  form.addEventListener('input', () => {
    dirty = true;
    renderState(state);
  });
  form.addEventListener('submit', async event => {
    event.preventDefault();
    if (locked || !dirty) return;
    const values = Object.fromEntries(fields.filter(field => !field.disabled)
      .map(field => [field.name, Number(field.value)]));
    if (await control('hik_configure', {hik_controls: values})) dirty = false;
    renderState(state);
  });

  const canvas = document.getElementById('cloudCanvas');
  const ctx = canvas.getContext('2d');
  const empty = document.getElementById('cloudEmpty');
  const message = document.getElementById('cloudMessage');
  const displayCount = document.getElementById('cloudCount');
  const displayScale = document.getElementById('cloudScale');
  const palette = ['#507b88', '#65b6b0', '#a1e0bf', '#dceda0', '#f4db91'];
  let samples = new Float32Array();
  let yaw = 0.65, pitch = 0.80, range = 12;
  let pointer = null;
  let available = false;
  let pending = false;
  let nextFetch = 0;
  let drawPending = false;

  function repaint() {
    if (drawPending) return;
    drawPending = true;
    requestAnimationFrame(() => {
      drawPending = false;
      drawCloud();
    });
  }

  function drawCloud() {
    const box = canvas.getBoundingClientRect();
    if (!box.width || !box.height) return;
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const width = Math.round(box.width * dpr), height = Math.round(box.height * dpr);
    if (canvas.width !== width || canvas.height !== height) {
      canvas.width = width;
      canvas.height = height;
    }
    ctx.clearRect(0, 0, width, height);
    if (!samples.length) return;
    const co = Math.cos(yaw), si = Math.sin(yaw), cp = Math.cos(pitch), sp = Math.sin(pitch);
    const meter = Math.min(width, height * 1.5) / (2 * range);
    function project(x, y, z) {
      return [width / 2 + (-si * x + co * y) * meter,
              height / 2 - ((co * x + si * y) * sp + z * cp) * meter];
    }
    const spacing = range < 10 ? 1 : range < 25 ? 2 : 5;
    const edge = spacing * Math.ceil(range / spacing);
    ctx.beginPath();
    for (let line = -edge; line <= edge; line += spacing) {
      ctx.moveTo(...project(-edge, line, 0));
      ctx.lineTo(...project(edge, line, 0));
      ctx.moveTo(...project(line, -edge, 0));
      ctx.lineTo(...project(line, edge, 0));
    }
    ctx.strokeStyle = '#1e363f';
    ctx.stroke();
    for (let i = 0; i < samples.length; i += 4) {
      const [x, y] = project(samples[i], samples[i + 1], samples[i + 2]);
      if (x < 0 || x >= width || y < 0 || y >= height) continue;
      ctx.fillStyle = palette[Math.min(palette.length - 1, Math.floor(samples[i + 3] / 16))];
      ctx.fillRect(x, y, 1.5 * dpr, 1.5 * dpr);
    }
    const [cx, cy] = project(0, 0, 0);
    ctx.fillStyle = '#ffffff';
    ctx.fillRect(cx - 2 * dpr, cy - 2 * dpr, 4 * dpr, 4 * dpr);
    displayScale.textContent = `视野 ${(2 * range).toFixed(0)} m`;
  }

  function zoom(scale) {
    range = Math.max(1.5, Math.min(120, range * scale));
    repaint();
  }

  function rotate(dx, dy) {
    yaw += dx;
    pitch = Math.max(-1.48, Math.min(1.48, pitch + dy));
    repaint();
  }

  canvas.addEventListener('pointerdown', event => {
    pointer = {id: event.pointerId, x: event.clientX, y: event.clientY};
    canvas.setPointerCapture(event.pointerId);
  });
  canvas.addEventListener('pointermove', event => {
    if (pointer?.id !== event.pointerId) return;
    rotate((event.clientX - pointer.x) * .01, (event.clientY - pointer.y) * .01);
    pointer.x = event.clientX;
    pointer.y = event.clientY;
  });
  canvas.addEventListener('lostpointercapture', () => { pointer = null; });
  canvas.addEventListener('wheel', event => {
    if (!samples.length) return;
    event.preventDefault();
    zoom(event.deltaY > 0 ? 1.12 : 1 / 1.12);
  }, {passive: false});
  canvas.addEventListener('keydown', event => {
    const actions = {
      ArrowLeft: () => rotate(-.12, 0), ArrowRight: () => rotate(.12, 0),
      ArrowUp: () => rotate(0, -.12), ArrowDown: () => rotate(0, .12),
      '+': () => zoom(1 / 1.12), '-': () => zoom(1.12),
    };
    if (Object.hasOwn(actions, event.key)) {
      event.preventDefault();
      actions[event.key]();
    }
  });
  document.getElementById('cloudReset').addEventListener('click', () => {
    yaw = .65;
    pitch = .80;
    range = 12;
    repaint();
  });
  window.addEventListener('resize', repaint);

  async function renderPoints(state) {
    const data = state.joint_capture;
    const age = data?.topics?.['/livox/lidar']?.age_ms;
    available = state.status !== 'stale' && age >= 0 && age < 2000;
    if (!available) {
      if (samples.length) {
        samples = new Float32Array();
        repaint();
      }
      displayCount.textContent = '等待点云';
      empty.hidden = false;
      message.textContent = state.devices?.lidar?.message || '';
      return;
    }
    if (document.hidden || pending || Date.now() < nextFetch) return;
    pending = true;
    try {
      const response = await fetch('/api/lidar-preview');
      if (!response.ok) throw new Error('等待点云预览');
      const payload = new DataView(await response.arrayBuffer());
      if (!available) return;
      if (payload.byteLength % 16) throw new Error('点云缓冲格式异常');
      const latest = new Float32Array(payload.byteLength / 4);
      for (let i = 0; i < latest.length; i++) latest[i] = payload.getFloat32(i * 4, true);
      samples = latest;
      const total = data?.lidar_points || 0;
      displayCount.textContent = total ? `${samples.length / 4} / ${total.toLocaleString('zh-CN')} 点` : `${samples.length / 4} 点`;
      empty.hidden = samples.length !== 0;
      message.textContent = samples.length ? '' : '当前帧无可显示的点';
      repaint();
    } catch (error) {
      if (available) {
        samples = new Float32Array();
        repaint();
        empty.hidden = false;
        message.textContent = error.message;
      }
    } finally {
      pending = false;
      nextFetch = Date.now() + 180;
    }
  }

  return {reset() {dirty = false; renderState(state);}, isDirty: () => dirty, render(state, recording, controlBusy) {
    renderHik(state, recording, controlBusy);
    renderPoints(state);
  }};
})();
