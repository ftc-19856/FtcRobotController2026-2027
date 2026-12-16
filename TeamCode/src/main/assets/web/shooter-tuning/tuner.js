'use strict';
(() => {
  const api = new URL(location.href);
  api.port = '8080';
  api.pathname = '/';
  api.search = '';
  api.hash = '';
  const byId = id => document.getElementById(id);
  const speedInput = byId('speedInput');
  const buttons = [...document.querySelectorAll('button[data-action]')];
  const resultActions = new Set(['HIT', 'MISS', 'HIGH', 'LOW', 'NOT_FIRED']);
  const setupActions = new Set(['POLLEN','NECTAR','PLUS_ONE','PLUS_FIVE','MINUS_ONE','MINUS_FIVE','HIVE_UP','HIVE_DOWN','INTAKE','BLOCKER']);
  const names = {HIT:'Made it',MISS:'Missed',HIGH:'High',LOW:'Low',NOT_FIRED:'Not fired'};
  let state = null, connected = false, busy = false, commandNumber = 0, commandError = '';
  const clientId = Math.random().toString(36).slice(2) + '-' + Date.now().toString(36);
  const format = (value, digits=1) => typeof value === 'number' && Number.isFinite(value) ? value.toFixed(digits) : '—';
  const endpoint = path => new URL(path, api);

  async function request(url, options={}) {
    const controller = new AbortController();
    const timer = setTimeout(() => controller.abort(), 2500);
    try {
      const response = await fetch(url, {...options, cache:'no-store', signal:controller.signal});
      if (!response.ok) throw new Error(await response.text());
      return await response.json();
    } finally { clearTimeout(timer); }
  }

  function render() {
    const active = connected && state?.running;
    byId('connection').textContent = connected ? (active ? 'Robot connected' : 'Waiting for START') : 'Connection lost';
    byId('connection').classList.toggle('good', !!active);
    if (commandError) byId('notice').textContent = commandError;
    else if (connected && state) byId('notice').textContent = state.message;
    byId('speed').textContent = state?.speedPercent ?? '—';
    const canSetSpeed = active && !busy && state.phase === 'READY';
    speedInput.disabled = !canSetSpeed;
    byId('applySpeed').disabled = !canSetSpeed;
    if (document.activeElement !== speedInput) speedInput.value = state?.speedPercent ?? '';
    byId('pollen').setAttribute('aria-pressed', String(state?.projectile === 'POLLEN'));
    byId('nectar').setAttribute('aria-pressed', String(state?.projectile === 'NECTAR'));
    byId('hiveUp').classList.toggle('selected', state?.hiveY === 83);
    byId('hiveDown').classList.toggle('selected', state?.hiveY === 55);
    byId('pose').textContent = `${format(state?.x)} / ${format(state?.y)}`;
    byId('heading').textContent = `${format(state?.heading)}°`;
    byId('distance').textContent = `${format(state?.distance)} in`;
    byId('velocity').textContent = `${format(state?.targetSpeed,0)} / ${format(state?.actualSpeed,0)} ticks/s`;
    byId('aim').textContent = state?.tracking ? 'Tracking' : 'Not tracking — check pose / turret range';
    byId('voltage').textContent = `${format(state?.voltage,2)} V`;
    byId('shooter').textContent = `Shooter ${state?.shooterOn ? 'ON' : 'OFF'}`;
    byId('intake').textContent = `Intake ${state?.intakeOn ? 'ON' : 'OFF'}`;
    byId('blocker').textContent = `Blocker ${state?.blockerOpen ? 'OPEN' : 'CLOSED'}`;
    byId('saved').textContent = state?.savedTrials ?? 0;
    byId('filename').textContent = state?.filename ?? 'A separate CSV is created for each tuning session.';
    const phase = state?.phase;
    const results = phase === 'READY' ? (state?.lastResults ?? []) : (state?.results ?? []);
    byId('resultLabel').textContent = phase === 'READY' && results.length ? 'Last saved burst, in firing order.'
      : phase === 'SCORING' ? `Mark shot ${Math.min(4,(state?.results?.length ?? 0)+1)} of 4.` : 'Shot 1 first, then 2, 3 and 4.';
    byId('slots').replaceChildren(...Array.from({length:4}, (_,i) => {
      const slot = document.createElement('li');
      const heading = document.createElement('strong');
      heading.textContent = `Shot ${i+1}`;
      slot.append(heading, document.createTextNode(names[results[i]] ?? 'Pending'));
      if (results[i]) slot.className = results[i] === 'HIT' ? 'made' : 'other';
      else if (phase === 'SCORING' && i === results.length) slot.className = 'current';
      return slot;
    }));
    for (const button of buttons) {
      const action = button.dataset.action;
      let allowed = active && !busy;
      if (setupActions.has(action)) allowed &&= phase === 'READY';
      if (resultActions.has(action)) allowed &&= phase === 'SCORING' && (state.results?.length ?? 0) < 4;
      if (action === 'START_BURST') allowed &&= phase === 'READY' && state.shooterOn && !!state.filename;
      if (action === 'FINISH_BURST') allowed &&= phase === 'FIRING';
      if (action === 'CLEAR_TRIAL') allowed &&= phase === 'FIRING' || phase === 'SCORING';
      if (action === 'CLEAR_CSV') allowed &&= phase === 'READY' && !!state.filename;
      if (action === 'UNDO') allowed &&= phase === 'SCORING' && (state.results?.length ?? 0) > 0;
      if (action === 'RETRY_SAVE') allowed &&= !!state.saveError;
      button.disabled = !allowed;
    }
    byId('retrySave').style.display = state?.saveError ? 'block' : 'none';
    const sessionUrl = endpoint('/projectile-shots.csv');
    if (state?.filename) sessionUrl.searchParams.set('session', state.filename);
    byId('sessionCsv').href = sessionUrl.href;
    byId('sessionCsv').setAttribute('aria-disabled', String(!state?.filename));
    byId('allCsv').href = endpoint('/projectile-shots.csv').href;
  }

  async function poll() {
    try {
      state = await request(endpoint('/projectile-tuning/state'));
      connected = true;
    } catch (_) {
      connected = false;
      byId('notice').textContent = 'Cannot reach the robot. Check the connection. No commands will be retried automatically.';
    }
    render();
  }

  async function command(action, speedPercent) {
    if (!connected || !state?.running || busy) return;
    if (action === 'CLEAR_CSV' && !window.confirm('Erase all saved rows in this session CSV? Older session files will be kept.')) return;
    commandError = '';
    busy = true;
    render();
    const id = `${clientId}-${++commandNumber}`;
    const token = state.token;
    const url = endpoint('/projectile-tuning/command');
    for (const [key,value] of Object.entries({id, token, action, trial:state.trialId ?? 0})) url.searchParams.set(key,value);
    if (action === 'SET_SPEED') url.searchParams.set('speed', speedPercent);
    try {
      await request(url, {method:'POST'});
      let acknowledged = false;
      for (let attempt=0; attempt<12; attempt++) {
        await poll();
        if (state?.token !== token) throw new Error('Tuning session changed; check the current setup.');
        if (state?.completedCommands?.includes(id)) { acknowledged = true; break; }
        await new Promise(resolve => setTimeout(resolve,100));
      }
      if (!acknowledged) throw new Error('Command not confirmed. Check the robot before pressing again.');
    } catch (error) {
      commandError = error.message || 'Connection lost; command outcome unknown.';
    } finally {
      busy = false;
      render();
    }
  }

  for (const button of buttons) button.addEventListener('click', () => command(button.dataset.action));
  byId('speedForm').addEventListener('submit', event => {
    event.preventDefault();
    if (!speedInput.disabled && speedInput.reportValidity()) command('SET_SPEED', speedInput.valueAsNumber);
  });
  async function refresh() { if (!busy) await poll(); setTimeout(refresh,250); }
  render();
  refresh();
})();
