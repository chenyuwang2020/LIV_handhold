/* Presentation and readiness state for the joint recorder. Device selection only controls recording. */
const jointWorkspace = (() => {
  const tabs = Array.from(document.querySelectorAll('[data-tab]'));
  const grid = document.querySelector('.monitor-grid');
  const card = document.querySelector('.recording-card');
  const $ = id => document.getElementById(id);
  let lastPath = '';
  let copyTimer;
  const selectors = Array.from(document.querySelectorAll('[data-record-device]'));
  const bits = {lidar:1, hik:2, x5:4};
  const names = {lidar:'MID360', hik:'海康', x5:'X5'};
  const selection = () => selectors.filter(input => input.checked).map(input => input.dataset.recordDevice);
  selectors.forEach(input => input.addEventListener('change', () => renderState(state)));

  function resizeViews() { requestAnimationFrame(() => window.dispatchEvent(new Event('resize'))); }
  function selectTab(name, focus = false) {
    for (const tab of tabs) {
      const active = tab.dataset.tab === name;
      tab.setAttribute('aria-selected', String(active));
      tab.tabIndex = active ? 0 : -1;
      $(tab.getAttribute('aria-controls')).hidden = !active;
      if (active && focus) tab.focus();
    }
    document.querySelector('.preview-switch').hidden = name !== 'monitor';
    resizeViews();
  }
  tabs.forEach((tab, index) => {
    tab.addEventListener('click', () => selectTab(tab.dataset.tab));
    tab.addEventListener('keydown', event => {
      let next;
      if (event.key === 'ArrowRight') next = (index + 1) % tabs.length;
      if (event.key === 'ArrowLeft') next = (index + tabs.length - 1) % tabs.length;
      if (event.key === 'Home') next = 0;
      if (event.key === 'End') next = tabs.length - 1;
      if (next === undefined) return;
      event.preventDefault();
      selectTab(tabs[next].dataset.tab, true);
    });
  });
  document.querySelectorAll('[data-focus]').forEach(button => {
    if (button.tagName !== 'BUTTON') return;
    button.addEventListener('click', () => {
      grid.dataset.focus = button.dataset.focus;
      document.querySelectorAll('button[data-focus]').forEach(item => {
        const active = item === button;
        item.classList.toggle('active', active);
        item.setAttribute('aria-pressed', String(active));
      });
      resizeViews();
    });
  });
  document.querySelectorAll('[data-view]').forEach(button => {
    button.setAttribute('aria-pressed', String(button.classList.contains('active')));
    button.addEventListener('click', () => {
      document.querySelectorAll('[data-view]').forEach(item => item.setAttribute('aria-pressed', String(item === button)));
    });
  });
  $('resetX5Settings').addEventListener('click', () => {settingsDirty = false; renderState(state);});
  $('resetHikSettings').addEventListener('click', () => jointTools.reset());
  $('copyPath').addEventListener('click', async () => {
    if (!lastPath) return;
    clearTimeout(copyTimer);
    try {
      await navigator.clipboard.writeText(lastPath);
      $('copyFeedback').textContent = '已复制';
    } catch (_) {
      const selection = window.getSelection();
      const range = document.createRange();
      range.selectNodeContents($('recordPath'));
      selection.removeAllRanges(); selection.addRange(range);
      $('copyFeedback').textContent = '已选中，请按 Ctrl+C';
    }
    copyTimer = setTimeout(() => { $('copyFeedback').textContent = ''; }, 3000);
  });

  function render(s, rec, busy, x5Dirty) {
    const online = Boolean(token) && s.status !== 'stale';
    const hikDirty = jointTools.isDirty();
    const capture = s.joint_capture || {};
    const devices = s.devices || {};
    busy = busy || Boolean(s.command_pending);
    for (const input of selectors) {
      if (rec.busy && rec.devices) input.checked = rec.devices.includes(input.dataset.recordDevice);
      input.disabled = !online || busy || Boolean(rec.busy);
    }
    const selected = selection();
    const has = name => selected.includes(name);
    const mask = selected.reduce((value,name) => value | bits[name], 0);
    const checks = {
      readyLidar: has('lidar') ? online && devices.lidar?.status === 'streaming' : null,
      readyHik: has('hik') ? online && (devices.hik?.status === 'streaming' || (!has('lidar') && devices.hik?.status === 'unsynced')) && !s.hik_controls?.applying : null,
      readyX5: has('x5') ? online && s.status === 'streaming' : null,
      readyExposure: has('x5') ? online && s.status === 'streaming' && (s.controls?.exposure_mode !== 'manual' || Boolean(s.exposure_verified)) : null,
    };
    for (const [id, ready] of Object.entries(checks)) {
      $(id).classList.toggle('ready', ready === true);
      $(id).classList.toggle('skipped', ready === null);
      $(id).querySelector('.check-mark').textContent = ready === null ? '−' : ready ? '✓' : '—';
      $(id).setAttribute('aria-label', $(id).lastElementChild.textContent + (ready === null ? '：未选择' : ready ? '：通过' : '：待就绪'));
    }
    const activeChecks = Object.values(checks).filter(value => value !== null);
    $('readyCount').textContent = `${activeChecks.filter(Boolean).length} / ${activeChecks.length}`;
    const dirty = (has('x5') && x5Dirty) || (has('hik') && hikDirty);
    const problem = capture.selections?.[String(mask)];
    const ready = online && mask && activeChecks.every(Boolean) && problem === '' && !dirty;
    $('recordStart').disabled = !ready || busy || Boolean(rec.busy);
    $('recordStop').disabled = !online || busy || !rec.can_stop;
    let reason;
    if (!online) reason = '服务连接中断，录制状态暂时未知';
    else if (busy) reason = '正在处理操作，请稍候';
    else if (rec.busy) reason = rec.status === 'recording' ? '正在录制：' + selected.map(name=>names[name]).join(' + ') : '正在启动或保存，请稍候';
    else if (!mask) reason = '请至少勾选一种录制设备';
    else if (dirty) reason = '所选设备有未应用的设置';
    else if (checks.readyLidar === false) reason = '等待 MID360 点云与 IMU';
    else if (checks.readyHik === false) reason = s.hik_controls?.applying ? '正在应用海康参数' : '等待海康图像' + (has('lidar') ? '与同步' : '');
    else if (checks.readyX5 === false) reason = '等待 X5 视频与 IMU';
    else if (checks.readyExposure === false) reason = '等待 X5 实际曝光核验';
    else if (problem !== '') reason = problem || '等待读取录制检查';
    else reason = ['error', 'interrupted'].includes(rec.status) ? '上次录制异常，所选设备已可重新录制' : '检查通过，可以开始录制';
    if (online && !rec.busy && !rec.message) $('recordHint').textContent = selected.length ? '录制：' + selected.map(name=>names[name]).join(' + ') + ' · 勾选只影响保存内容' : '在顶部设备卡片中勾选「录制」，预览不受影响。';
    $('startReason').textContent = reason;
    $('startReason').classList.toggle('ready', Boolean(ready && !rec.busy && !busy));
    $('resetX5Settings').disabled = !x5Dirty || busy || Boolean(rec.busy);
    $('resetHikSettings').disabled = !hikDirty || busy || Boolean(rec.busy);
    $('settingsPending').hidden = !(x5Dirty || hikDirty);
    $('diagnosticAlert').hidden = !(s.imu_gaps || s.backwards || s.invalid_video_ts || s.decode_errors || s.queue_drops);
    card.dataset.recording = online ? rec.status || 'idle' : 'unknown';
    const connection = $('connection');
    connection.className = 'status ' + (!online ? 'error' : ready ? 'online' : '');
    connection.querySelector('span').textContent = !online ? '服务连接中断' : rec.busy ? (rec.status === 'recording' ? '正在录制' : '正在处理录制') : ready ? (selected.length === 3 ? '三设备就绪' : '所选设备就绪') : '等待录制就绪';
    if (!online) {
      $('recordBadge').textContent = '状态未知';
      $('recordBadge').className = 'badge warn';
      $('recordHint').textContent = '请检查本机启动终端。服务可能仍在录制，连接恢复后将自动更新。';
      for (const name of ['lidar', 'hik', 'x5']) {
        $(name + 'Badge').textContent = '状态未知';
        $(name + 'Badge').className = 'badge warn';
        $(name + 'Info').textContent = '服务连接中断，等待恢复';
        $(name + 'Counts').textContent = '上次数据已过期';
      }
    }
    const previous = !rec.busy && Boolean(rec.path);
    $('recordTimeLabel').textContent = previous ? '最近一次录制时长' : '本次录制时长';
    $('recordDetailsLabel').textContent = previous ? '最近一次录制数据' : '本次录制数据';
    lastPath = rec.path || rec.root || '';
    $('copyPath').disabled = !lastPath;
    $('readySummary').textContent = $('readyCount').textContent;
    $('recordPath').title = lastPath;
    $('startReason').title = $('startReason').textContent;
    $('recordHint').title = $('recordHint').textContent;
    const anomaly = Object.values(rec.timing_gaps || {}).some(value => value > 0);
    const resultText = !online ? '录制状态未知' : ['error', 'interrupted'].includes(rec.status) ? '录制异常 · 查看明细' :
      rec.status === 'complete' ? (anomaly ? '已保存 · 有时间戳告警' : '已保存 · 查看明细') : rec.busy ? '录制与保存期间参数锁定' : '';
    $('recordCompactResult').textContent = resultText;
    $('recordCompactResult').classList.toggle('warn', anomaly || ['error','interrupted'].includes(rec.status));

  }
  for (const [button, id] of [['showRecordDetails','recordDialog'],['showPowerDetails','powerDialog']]) {
    $(button).addEventListener('click', () => $(id).showModal());
  }
  document.querySelectorAll('[data-close-dialog]').forEach(button => {
    button.addEventListener('click', () => $(button.dataset.closeDialog).close());
  });
  // Canvas backing sizes follow their visible panels, including a browser resize.
  const observer = new ResizeObserver(resizeViews);
  document.querySelectorAll('.feed, .cloud-feed, .chart-card').forEach(element => observer.observe(element));
  return {render, selection};
})();
