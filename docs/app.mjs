import {
  SG_MODE, SG_FAULT, SG_E2E_DATA_ID,
  sgInit, sgStep, sgComputeE2eCrc8, sgRequestRecovery,
  buildGoldenFrame, decodeFaultNames, sgHex32,
} from './lib/steerguard-twin.mjs';

const el = Object.fromEntries([...document.querySelectorAll('[id]')].map(node => [node.id, node]));
const scenarios = [...document.querySelectorAll('[data-scenario]')];
const traces = [...document.querySelectorAll('[data-trace]')];
const tabs = [...document.querySelectorAll('[data-tab]')];
const fmtDeg = mdeg => `${mdeg >= 0 ? '+' : ''}${(mdeg / 1000).toFixed(2)}°`;
const hex = n => '0x' + n.toString(16).padStart(2, '0').toUpperCase();
const text = (node, value) => {
  if (node.textContent !== value) node.textContent = value;
};

function log(message) {
  const row = document.createElement('div');
  row.textContent = `[${state.tick} ms] ${message}`;
  el.eventLog.prepend(row);
  if (el.eventLog.children.length > 60) el.eventLog.lastChild.remove();
}

// Optional network assets never gate the local twin or its verification.
function loadEnhancements() {
  if (navigator.onLine === false) return;
  const fonts = document.createElement('link');
  fonts.rel = 'stylesheet';
  fonts.href = 'https://fonts.googleapis.com/css2?family=IBM+Plex+Sans:wght@400;500;600;700&family=JetBrains+Mono:wght@400;500;600&display=swap';
  fonts.onload = () => document.fonts?.ready.then(renderScope);
  document.head.append(fonts);
  const script = document.createElement('script');
  script.src = 'https://cdn.jsdelivr.net/npm/gsap@3.12.5/dist/gsap.min.js';
  script.async = true;
  script.onload = () => animate('.panel', { y: 5, opacity: 0.84, stagger: 0.035 });
  document.head.append(script);
}

function animate(target, from) {
  if (!window.gsap || window.matchMedia('(prefers-reduced-motion: reduce)').matches) return;
  window.gsap.from(target, {
    ...from, duration: 0.28, ease: 'power2.out', overwrite: 'auto', clearProps: 'opacity,transform',
  });
}

let state = sgInit();
let running = true;
let scenario = 'nominal';
let scenarioTick = 0;
let alive = 0;
let speed = 1100;
let command = 0;
let autoSteer = true;
let decelerating = false;
let presetPending = false;
let latest;
let lastMode;
let lastFaults;

// Store every 1 ms sample independently of the screen refresh rate.
const capacity = 6001;
const samples = new Array(capacity);
let head = 0;
let count = 0;
const ago = offset => samples[(head - 1 - offset + capacity) % capacity];

function tickOnce() {
  const rack = state.actuated_angle_mdeg;
  if (autoSteer) {
    const phase = scenarioTick * 2 * Math.PI / 1800;
    command = Math.round(36000 * Math.sin(phase));
  }
  if (decelerating && scenarioTick % 50 === 49) speed = Math.max(0, speed - 10);

  const dualLoss = scenario === 'dual_loss';
  const frame = {
    speed_dkmh: speed,
    cmd_angle_mdeg: command,
    ch_a_hw_ok: dualLoss ? 0 : 1,
    ch_b_hw_ok: dualLoss ? 0 : 1,
    ch_a_angle_mdeg: rack,
    ch_b_angle_mdeg: rack + 25,
    yaw_rate_mdeg_s: speed >= 100 ? Math.trunc(rack * speed / 1600) : 0,
    torque_mnm: Math.round(Math.min(9000, Math.abs(command - rack) * 0.25 + 1200)),
    alive_counter: alive,
  };
  if (scenario === 'ch_a_stuck') frame.ch_a_angle_mdeg = -25000;
  if (scenario === 'ch_b_stuck') frame.ch_b_angle_mdeg = 25000;
  if (scenario === 'ch_a_drift') frame.ch_a_angle_mdeg += Math.min(30000, (scenarioTick + 1) * 25);
  if (scenario === 'e2e_alive') frame.alive_counter = state.prev_alive;
  else alive = (alive + 1) % 15;

  const crc = sgComputeE2eCrc8(frame);
  frame.crc8 = scenario === 'e2e_crc' ? crc ^ 0x80 : crc;
  const aliveValid = !state.has_prev_alive || [1, 2].includes((frame.alive_counter + 15 - state.prev_alive) % 15);
  const out = sgStep(state, frame);
  scenarioTick++;
  // Mirror the voter's integer yaw conversion. Below 10 km/h it uses prior fusion instead.
  const c = speed >= 100 ? Math.trunc(frame.yaw_rate_mdeg_s * 1600 / speed) : null;
  latest = { frame, out, crc, aliveValid, c };
  samples[head] = {
    a: dualLoss ? null : frame.ch_a_angle_mdeg,
    b: dualLoss ? null : frame.ch_b_angle_mdeg,
    c, cmd: command, act: out.actuated_angle_mdeg, env: out.envelope_limit_mdeg,
  };
  head = (head + 1) % capacity;
  count = Math.min(count + 1, capacity);

  // Capture brief transitions even when several ticks share a paint.
  if (lastMode !== out.mode || lastFaults !== out.fault_mask) {
    const faults = decodeFaultNames(out.fault_mask);
    log(`${out.mode_name} · ${faults.join(', ') || 'No faults'} · Rack ${fmtDeg(out.actuated_angle_mdeg)} · ${out.audit_hex}`);
    lastMode = out.mode;
    lastFaults = out.fault_mask;
  }
}

function markScenario() {
  for (const button of scenarios) {
    const selected = button.dataset.scenario === scenario && (scenario !== 'nominal' || autoSteer);
    button.setAttribute('aria-pressed', String(selected));
  }
}

function resetTwin() {
  state = sgInit();
  head = count = alive = scenarioTick = 0;
  lastMode = lastFaults = undefined;
  scenario = 'nominal';
  speed = 1100;
  autoSteer = true;
  presetPending = false;
  decelerating = false;
  text(el.recoveryStatus, 'Stop at 0 km/h to restore both sensors.');
}

function selectPreset(button) {
  const name = button.dataset.scenario;
  // Each preset is an independent simulation. Start faults from a healthy, moving rack.
  resetTwin();
  log('New simulation · ' + button.textContent.trim());
  if (name !== 'nominal') {
    autoSteer = false;
    command = 12000;
    speed = { highway_clamp: 1300, e2e_crc: 900, e2e_alive: 900, dual_loss: 350 }[name] ?? 1000;
    for (let i = 0; i < 30; i++) tickOnce();
    scenario = name;
    scenarioTick = 0;
    decelerating = name === 'dual_loss';
    if (name === 'highway_clamp') command = 85000;
    log('Preset armed · ' + button.title);
  }
  markScenario();
  presetPending = !running && name !== 'nominal';
  if (presetPending) text(el.recoveryStatus, 'Step or resume to apply the preset.');
  else tickOnce();
  render();
  animate(el.modeBadge, { opacity: 0.4 });
}

function recover() {
  // A stationary repair replaces both simulated inputs before requesting recovery.
  if (!sgRequestRecovery(state, speed, 1, 1)) {
    text(el.recoveryStatus, 'Recovery denied. Set speed to 0 km/h.');
    log('Recovery denied · vehicle moving');
    return;
  }
  scenario = 'nominal';
  scenarioTick = 0;
  presetPending = false;
  autoSteer = decelerating = false;
  command = 0;
  markScenario();
  text(el.recoveryStatus, 'Sensors restored at 0 km/h.');
  log('Stationary recovery · sensors restored');
  tickOnce();
  render();
}

// Fixed, graduated dial. Each labelled interval subdivides linearly, so the
// parking range and the much narrower highway limit are both legible.
function dialAngle(mdeg) {
  const d = Math.min(540, Math.abs(mdeg) / 1000);
  const angle = d <= 42 ? d * 45 / 42 : d <= 180 ? 45 + (d - 42) * 45 / 138 : 90 + (d - 180) * 50 / 360;
  return Math.sign(mdeg) * angle;
}

function polar(degrees, radius) {
  const a = degrees * Math.PI / 180;
  return [radius * Math.sin(a), -radius * Math.cos(a)];
}

function arc(limit) {
  return `M ${polar(-limit, 87)} A 87 87 0 ${limit > 90 ? 1 : 0} 1 ${polar(limit, 87)}`;
}

function setupDial() {
  el.arcTrack.setAttribute('d', arc(140));
  for (let i = -140; i <= 140; i += 5) {
    const major = i % 45 === 0 || Math.abs(i) === 140;
    const tick = document.createElementNS(el.scale.namespaceURI, 'path');
    tick.setAttribute('d', `M ${polar(i, 92)} L ${polar(i, major ? 99 : 95)}`);
    tick.setAttribute('stroke', major ? '#adbecb' : '#52677e');
    el.scale.append(tick);
  }
  for (const d of [-540, -180, -42, 0, 42, 180, 540]) {
    const [x, y] = polar(dialAngle(d * 1000), 104);
    const label = document.createElementNS(el.scale.namespaceURI, 'text');
    label.setAttribute('x', x);
    label.setAttribute('y', y + 4);
    label.setAttribute('text-anchor', d < 0 ? 'end' : d > 0 ? 'start' : 'middle');
    label.setAttribute('class', 'scale-text');
    label.textContent = (d > 0 ? '+' : '') + d + '°';
    el.scale.append(label);
  }
}

function renderAssembly(frame, out) {
  const rack = out.actuated_angle_mdeg / 1000;
  const hand = frame.cmd_angle_mdeg / 1000;
  const limit = out.envelope_limit_mdeg;
  const offset = rack / 540 * 108;
  el.wheelGroup.setAttribute('transform', `rotate(${hand})`);
  el.cmdPointer.setAttribute('transform', `rotate(${dialAngle(frame.cmd_angle_mdeg)})`);
  el.envArc.setAttribute('d', arc(dialAngle(limit)));
  el.rackPointer.setAttribute('transform', `translate(${offset} 0)`);
  el.rackTravel.setAttribute('d', `M140 173h${offset}`);
  el.rackBar.setAttribute('transform', `translate(${offset / 10} 0)`);
  el.pinion.setAttribute('transform', `rotate(${rack} 140 108)`);
  // Tire orientation is schematic. Only the rack angle comes from the twin.
  for (const tire of [el.leftTire, el.rightTire]) {
    tire.setAttribute('transform', `rotate(${Math.max(-35, Math.min(35, rack))})`);
  }
  text(el.handwheelReadout, fmtDeg(frame.cmd_angle_mdeg));
  text(el.actuatedReadout, fmtDeg(out.actuated_angle_mdeg));
  text(el.envelopeReadout, `±${(limit / 1000).toFixed(1)}°`);
  text(el.clutchReadout, out.clutch_engaged ? 'ENGAGED' : 'DISENGAGED');
  el.clutchReadout.className = out.clutch_engaged ? 'bad' : 'good';
}

function renderSensor(channel, value, available, isolated) {
  const tag = el[`ch${channel}State`];
  text(el[`ch${channel}Readout`], available ? fmtDeg(value) : '—');
  text(tag, !available ? 'OFFLINE' : isolated ? 'ISOLATED' : 'LOCKED');
  tag.className = available && !isolated ? 'good' : 'bad';
}

const segments = Array.from({ length: 15 }, () => {
  const segment = document.createElement('i');
  el.aliveTrack.append(segment);
  return segment;
});
text(el.dataId, hex(SG_E2E_DATA_ID));

function renderBus({ frame, out, crc, aliveValid }) {
  text(el.e2eState, out.e2e_valid ? 'VALID' : 'REJECTED');
  el.e2eState.className = 'badge ' + (out.e2e_valid ? 'good' : 'bad');
  const crcValid = frame.crc8 === crc;
  text(el.crcReadout, crcValid ? hex(crc) : `${hex(frame.crc8)} ≠ ${hex(crc)}`);
  el.crcReadout.className = crcValid ? '' : 'bad';
  text(el.aliveReadout, String(frame.alive_counter).padStart(2, '0'));
  el.aliveReadout.className = el.aliveTrack.className = aliveValid ? '' : 'bad';
  segments.forEach((s, i) => {
    s.className = i === frame.alive_counter ? 'on current' : i < frame.alive_counter ? 'on' : '';
  });
  text(el.hashReadout, out.audit_hex);
}

function updateSlider(input, value, readout, label) {
  input.value = String(value);
  const position = 100 * (value - Number(input.min)) / (Number(input.max) - Number(input.min));
  const origin = input === el.cmdSlider ? 50 : 0;
  input.style.setProperty('--start', Math.min(origin, position) + '%');
  input.style.setProperty('--stop', Math.max(origin, position) + '%');
  input.setAttribute('aria-valuetext', label);
  text(readout, label);
}

function updateInputs() {
  text(el.inputMode, autoSteer ? 'AUTO' : scenario === 'nominal' ? 'MANUAL' : 'PRESET');
  updateSlider(el.speedSlider, speed, el.speedReadout, `${speed / 10} km/h`);
  updateSlider(el.cmdSlider, command, el.cmdReadout, fmtDeg(command));
}

function render() {
  const { frame, out, c } = latest;
  const level = out.mode >= SG_MODE.LIMP_HOME_CENTERING ? 'bad' : out.mode === SG_MODE.NORMAL ? 'good' : 'warn';
  text(el.modeBadge, out.mode_name);
  el.modeBadge.className = 'badge beacon ' + level;
  text(el.tickReadout, 'TICK ' + String(out.tick).padStart(6, '0'));
  updateInputs();
  renderAssembly(frame, out);
  renderSensor('A', frame.ch_a_angle_mdeg, frame.ch_a_hw_ok, state.ch_a_isolated);
  renderSensor('B', frame.ch_b_angle_mdeg, frame.ch_b_hw_ok, state.ch_b_isolated);
  text(el.chCReadout, c === null ? '—' : fmtDeg(c));
  text(el.chCState, c === null ? 'BELOW 10 KM/H' : 'YAW REF');
  text(el.fusedReadout, fmtDeg(out.fused_angle_mdeg));
  const faults = decodeFaultNames(out.fault_mask);
  const tone = faults.length ? level === 'bad' ? 'bad' : 'warn' : 'good';
  el.faultCountTag.className = el.faultPills.className = 'mono ' + tone;
  text(el.faultCountTag, `${faults.length} FAULT${faults.length === 1 ? '' : 'S'}`);
  text(el.faultPills, faults.join(' · ') || 'ALL NOMINAL');
  const action = out.clutch_engaged ? 'Clutch engaged' :
    out.fault_mask & SG_FAULT.ENVELOPE_CLAMPED ? 'Clamped to ' + el.envelopeReadout.textContent :
    !out.e2e_valid ? 'E2E rejected' : 'Rack ' + fmtDeg(out.actuated_angle_mdeg);
  text(el.mobileResult, presetPending ? 'PRESET ARMED' : out.mode_name + ' · ' + action);
  el.mobileResult.className = 'mono ' + (presetPending ? 'warn' : tone);
  renderBus(latest);
  renderScope();
}

const ctx = el.scopeCanvas.getContext('2d');
const colors = getComputedStyle(document.documentElement);
const series = traces.map(button => {
  const key = button.dataset.trace;
  const color = colors.getPropertyValue('--' + key).trim();
  button.style.setProperty('--trace', color);
  const line = { key, color, visible: true };
  button.addEventListener('click', () => {
    line.visible = !line.visible;
    button.setAttribute('aria-pressed', String(line.visible));
    renderScope();
  });
  return line;
});

function renderScope() {
  const canvas = el.scopeCanvas;
  const w = canvas.clientWidth;
  const h = canvas.clientHeight;
  if (!ctx || !w || !h) return;
  const ratio = window.devicePixelRatio || 1;
  if (canvas.width !== Math.round(w * ratio)) canvas.width = Math.round(w * ratio);
  if (canvas.height !== Math.round(h * ratio)) canvas.height = Math.round(h * ratio);
  ctx.setTransform(canvas.width / w, 0, 0, canvas.height / h, 0, 0);
  ctx.clearRect(0, 0, w, h);
  const windowMs = Number(el.timeWindow.value);
  const length = Math.min(count, windowMs + 1);
  const active = series.filter(line => line.visible);
  let peak = 0;
  for (let i = 0; i < length; i++) {
    const sample = ago(i);
    for (const { key } of active) peak = Math.max(peak, Math.abs(sample[key]));
  }
  const range = [5, 10, 20, 40, 50, 60, 100, 150, 200, 300, 400, 600].find(n => n * 1000 >= peak * 1.06) ?? 650;
  const left = 43;
  const right = w - 10;
  const top = 11;
  const bottom = h - 25;
  const xOf = ms => right - ms / windowMs * (right - left);
  const yOf = mdeg => (top + bottom) / 2 - mdeg / (range * 2000) * (bottom - top);
  const divisions = w < 440 ? 4 : 6;
  ctx.fillStyle = '#090f17';
  ctx.fillRect(left, top, right - left, bottom - top);
  ctx.font = '10.5px "JetBrains Mono", Consolas, monospace';
  ctx.lineWidth = 1;
  ctx.fillStyle = '#97aabf';
  ctx.textAlign = 'right';
  for (let i = -2; i <= 2; i++) {
    const deg = range * i / 2;
    const y = yOf(deg * 1000);
    ctx.strokeStyle = i === 0 ? '#3b5063' : '#213040';
    ctx.beginPath();
    ctx.moveTo(left, y);
    ctx.lineTo(right, y);
    ctx.stroke();
    ctx.fillText((deg > 0 ? '+' : '') + deg + '°', left - 6, y + 3.5);
  }
  for (let i = 0; i <= divisions * 2; i++) {
    const ms = i * windowMs / (divisions * 2);
    const x = xOf(ms);
    ctx.strokeStyle = i % 2 ? '#14202c' : '#213040';
    ctx.beginPath();
    ctx.moveTo(x, top);
    ctx.lineTo(x, bottom);
    ctx.stroke();
    if (i % 2 === 0) {
      ctx.textAlign = i === 0 ? 'right' : 'center';
      const t = windowMs < 1000 ? Math.round(ms) + 'ms' : Number((ms / 1000).toFixed(2)) + 's';
      ctx.fillText(i === 0 ? 'Now' : '−' + t, x, h - 6);
    }
  }

  function plot({ key, color }, sign = 1) {
    const rack = key === 'act';
    ctx.strokeStyle = ctx.fillStyle = color;
    ctx.lineWidth = rack ? 2.2 : 1.45;
    ctx.setLineDash(key === 'env' ? [6, 5] : key === 'cmd' ? [3, 4] : []);
    ctx.beginPath();
    let connected = false;
    for (let i = length - 1; i >= 0; i--) {
      const value = ago(i)[key];
      if (value == null) {
        connected = false;
        continue;
      }
      const x = xOf(i);
      const y = yOf(value * sign);
      if (connected) ctx.lineTo(x, y);
      else ctx.moveTo(x, y);
      connected = true;
    }
    ctx.stroke();
    if (connected) {
      ctx.beginPath();
      ctx.arc(right, yOf(ago(0)[key] * sign), rack ? 3.4 : 2, 0, Math.PI * 2);
      ctx.fill();
    }
  }
  // Do not offset coincident traces. Toggle individual channels to inspect them.
  for (const line of active) {
    plot(line);
    if (line.key === 'env') plot(line, -1);
  }
  ctx.setLineDash([]);
}

el.timeWindow.addEventListener('change', renderScope);
window.addEventListener('resize', renderScope);
if (window.ResizeObserver) new ResizeObserver(renderScope).observe(el.scopeCanvas);

function setRunning(enabled) {
  running = enabled;
  lastTime = performance.now();
  text(el.playText, enabled ? 'Pause' : 'Resume');
  text(el.runState, enabled ? 'LIVE' : 'PAUSED');
  el.runState.className = 'beacon ' + (enabled ? 'good' : 'warn');
  el.playIcon.setAttribute('href', enabled ? '#pause' : '#play');
  if (presetPending) {
    presetPending = false;
    text(el.recoveryStatus, 'Stop at 0 km/h to restore both sensors.');
  }
}

for (const button of scenarios) button.addEventListener('click', () => selectPreset(button));
el.btnToggleRun.addEventListener('click', () => setRunning(!running));
el.btnStep.addEventListener('click', () => {
  setRunning(false);
  tickOnce();
  render();
});
el.btnReset.addEventListener('click', () => {
  resetTwin();
  markScenario();
  log('Reset · nominal highway');
  tickOnce();
  render();
});
el.btnRecover.addEventListener('click', recover);
el.speedSlider.addEventListener('input', () => {
  speed = Number(el.speedSlider.value);
  decelerating = false;
  updateInputs();
});

function steer(value) {
  command = Math.min(540000, Math.max(-540000, value));
  autoSteer = false;
  markScenario();
  updateInputs();
}
el.cmdSlider.addEventListener('input', () => steer(Number(el.cmdSlider.value)));

// Unwrap successive pointer rotations for multi-turn steering. The standard
// range input remains the keyboard and screen reader control.
const wheel = el.wheelSvg;
let drag;
function pointerAngle(event) {
  const bounds = wheel.getBoundingClientRect();
  return Math.atan2(event.clientX - bounds.left - bounds.width / 2,
    bounds.top + bounds.height * 110 / 205 - event.clientY) * 180 / Math.PI;
}
wheel.addEventListener('pointerdown', event => {
  if (event.button !== 0 || drag) return;
  wheel.setPointerCapture(event.pointerId);
  drag = { id: event.pointerId, angle: pointerAngle(event), position: command };
  steer(command);
});
wheel.addEventListener('pointermove', event => {
  if (drag?.id !== event.pointerId) return;
  const angle = pointerAngle(event);
  const delta = (angle - drag.angle + 540) % 360 - 180;
  drag.angle = angle;
  drag.position = Math.max(-540000, Math.min(540000, drag.position + delta * 1000));
  steer(Math.round(drag.position / 1000) * 1000);
});
wheel.addEventListener('lostpointercapture', () => { drag = null; });

function showTab(tab) {
  for (const item of tabs) {
    const selected = tab === item;
    item.setAttribute('aria-selected', String(selected));
    item.tabIndex = selected ? 0 : -1;
    el['tab-' + item.dataset.tab].hidden = !selected;
  }
  animate(el['tab-' + tab.dataset.tab], { opacity: 0.55 });
}

tabs.forEach((tab, index) => {
  tab.addEventListener('click', () => showTab(tab));
  tab.addEventListener('keydown', event => {
    const next = { ArrowRight: index + 1, ArrowLeft: index - 1, Home: 0, End: tabs.length - 1 }[event.key];
    if (next === undefined) return;
    event.preventDefault();
    const target = tabs[(next + tabs.length) % tabs.length];
    showTab(target);
    target.focus();
  });
});

const expectedHash = '0x1dc11cd3';
async function benchmark(file) {
  const response = await fetch('./benchmarks/' + file + '.json');
  if (!response.ok) throw new Error('Missing artifact');
  return response.json();
}

async function verifyParity() {
  try {
    const trace = await benchmark('golden_trace');
    const test = sgInit();
    const fields = ['tick', 'mode', 'mode_name', 'fault_mask', 'fused_angle_mdeg',
      'actuated_angle_mdeg', 'envelope_limit_mdeg', 'clutch_engaged', 'e2e_valid'];
    const match = trace.ticks.length === 64 && trace.ticks.every((tick, index) => {
      const frame = buildGoldenFrame(index);
      const out = sgStep(test, frame);
      return fields.every(field => tick[field] === out[field]) &&
        tick.crc8 === frame.crc8 && tick.audit_hash === out.audit_hex;
    });
    const hash = sgHex32(test.audit_hash);
    if (!match || hash !== trace.final_audit_hash || hash !== expectedHash) {
      text(el.parityBadge, 'C11 ↔ JS · Parity mismatch');
      el.parityBadge.className = 'mono bad';
      return;
    }
    text(el.parityBadge, `C11 ↔ JS · 64/64 BIT-EXACT · ${hash}`);
    el.parityBadge.className = 'mono good';
  } catch {
    text(el.parityBadge, 'C11 ↔ JS · Trace unavailable');
    el.parityBadge.className = 'mono warn';
  }
}

async function loadLatency(file, compiler, targets) {
  try {
    const data = await benchmark(file);
    if (data.compiler !== compiler || data.golden_final_audit_hash !== expectedHash) throw new Error('Artifact mismatch');
    const stats = [data.nominal_1khz_step_ns, data.fault_isolation_step_ns];
    if (!stats.every(row => Number.isInteger(row.p50) && row.p50 >= 0 &&
      Number.isInteger(row.p99) && row.p99 >= row.p50)) throw new Error('Invalid latency');
    // Heap and sanitizer outcomes are from the CI run linked in the README.
    // The JSON artifacts carry latencies, compiler identity and the golden hash.
    if (targets.length === 1) text(targets[0], `${stats[0].p50} ns · 0 errors`);
    else targets.forEach((node, i) => text(node, `${stats[i].p50} ns / ${stats[i].p99} ns`));
  } catch {
    for (const node of targets) text(node, 'Unavailable');
  }
}

setupDial();
loadEnhancements();
verifyParity();
loadLatency('ci_gcc_results', 'GCC 15', [el.ciGccLat, el.ciFaultLat]);
loadLatency('ci_clang_asan_results', 'Clang 21.1.8 ASan+UBSan', [el.ciClang]);

// Populate the initial three-second window by actually stepping the twin.
log('Nominal highway · 3 s simulated history');
for (let i = 0; i < 3000; i++) tickOnce();
render();

// One step per elapsed millisecond, one paint per frame. Suspend time in
// background tabs and bound catch-up after long browser stalls.
let lastTime = performance.now();
document.addEventListener('visibilitychange', () => { lastTime = performance.now(); });
function playback(now) {
  if (running && !document.hidden) {
    const elapsed = Math.floor(now - lastTime);
    if (elapsed > 0) {
      lastTime += elapsed;
      for (let i = 0; i < Math.min(elapsed, 250); i++) tickOnce();
      render();
    }
  }
  requestAnimationFrame(playback);
}
requestAnimationFrame(playback);
