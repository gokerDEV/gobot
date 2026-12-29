import { MonteCarloLocalizer, type MCLMetrics } from '../src/mcl';

const SUN = '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"><circle cx="12" cy="12" r="4"/><path d="M12 2v2m0 16v2M4.93 4.93l1.41 1.41m11.32 11.32 1.41 1.41M2 12h2m16 0h2M6.34 17.66l-1.41 1.41M19.07 4.93l-1.41 1.41"/></svg>';
const MOON = '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"><path d="M12 3a6 6 0 0 0 9 9 9 9 0 1 1-9-9Z"/></svg>';

const root = document.documentElement;
const themeBtn = document.getElementById('theme-toggle');

function isDark(): boolean {
  if (root.dataset.theme === 'dark') return true;
  if (root.dataset.theme === 'light') return false;
  return window.matchMedia('(prefers-color-scheme: dark)').matches;
}

function renderThemeIcon(): void {
  if (!themeBtn) return;
  themeBtn.innerHTML = isDark() ? SUN : MOON;
}

const savedTheme = localStorage.getItem('gobot-theme');
if (savedTheme === 'dark' || savedTheme === 'light') root.dataset.theme = savedTheme;
renderThemeIcon();

themeBtn?.addEventListener('click', () => {
  const next = isDark() ? 'light' : 'dark';
  root.dataset.theme = next;
  localStorage.setItem('gobot-theme', next);
  renderThemeIcon();
  draw();
});

/* ── Simulator Setup ──────────────────────────────────────────────────────── */

const W = 680;
const H = 400;
const mcl = new MonteCarloLocalizer({
  worldWidth: W,
  worldHeight: H,
  particleCount: 350,
  forwardNoise: 3.5,
  turnNoise: 0.08,
  senseNoise: 24,
  randomRecoveryRate: 0.03,
});

const canvas = document.getElementById('mcl-canvas') as HTMLCanvasElement;
const ctx = canvas.getContext('2d')!;
let showSensePulse = false;
let sensePulseTimer: number | null = null;
let autoTimer: number | null = null;

function resizeCanvas(): void {
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  canvas.width = W * dpr;
  canvas.height = H * dpr;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
}

function draw(): void {
  const dark = isDark();
  ctx.clearRect(0, 0, W, H);

  // Blueprint grid background
  ctx.fillStyle = dark ? '#0c0c0e' : '#ffffff';
  ctx.fillRect(0, 0, W, H);

  ctx.strokeStyle = dark ? 'rgba(255,255,255,0.055)' : 'rgba(0,0,0,0.055)';
  ctx.lineWidth = 1;
  for (let x = 40; x < W; x += 40) {
    ctx.beginPath();
    ctx.moveTo(x, 0);
    ctx.lineTo(x, H);
    ctx.stroke();
  }
  for (let y = 40; y < H; y += 40) {
    ctx.beginPath();
    ctx.moveTo(0, y);
    ctx.lineTo(W, y);
    ctx.stroke();
  }

  // Sensor measurement range circles & rays
  if (showSensePulse && mcl.lastMeasurements.length === mcl.landmarks.length) {
    mcl.landmarks.forEach((lm, idx) => {
      const dist = mcl.lastMeasurements[idx];
      ctx.save();
      ctx.strokeStyle = `${lm.color}55`;
      ctx.setLineDash([5, 5]);
      ctx.lineWidth = 1.25;
      ctx.beginPath();
      ctx.arc(lm.x, lm.y, dist, 0, Math.PI * 2);
      ctx.stroke();

      ctx.setLineDash([]);
      ctx.strokeStyle = `${lm.color}44`;
      ctx.beginPath();
      ctx.moveTo(mcl.robot.x, mcl.robot.y);
      ctx.lineTo(lm.x, lm.y);
      ctx.stroke();
      ctx.restore();
    });
  }

  // Particle cloud
  const maxW = mcl.particles.reduce((m, p) => (p.weight > m ? p.weight : m), 1e-6);
  for (const p of mcl.particles) {
    const ratio = Math.min(1, p.weight / maxW);
    const r = 1.8 + ratio * 3.4;
    ctx.fillStyle = dark
      ? `rgba(251, 146, 60, ${0.22 + ratio * 0.72})`
      : `rgba(234, 88, 12, ${0.22 + ratio * 0.72})`;
    ctx.beginPath();
    ctx.arc(p.x, p.y, r, 0, Math.PI * 2);
    ctx.fill();

    ctx.strokeStyle = dark
      ? `rgba(251, 146, 60, ${0.2 + ratio * 0.5})`
      : `rgba(234, 88, 12, ${0.2 + ratio * 0.5})`;
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(p.x, p.y);
    ctx.lineTo(p.x + Math.cos(p.heading) * (r + 5), p.y + Math.sin(p.heading) * (r + 5));
    ctx.stroke();
  }

  // Estimated posterior mean pose + 1-sigma spread circle
  const { pose: est, spreadPx } = mcl.estimatePose();
  ctx.save();
  ctx.strokeStyle = dark ? 'rgba(251, 146, 60, 0.75)' : 'rgba(234, 88, 12, 0.8)';
  ctx.setLineDash([4, 4]);
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.arc(est.x, est.y, Math.max(8, Math.min(140, spreadPx)), 0, Math.PI * 2);
  ctx.stroke();

  ctx.setLineDash([]);
  ctx.fillStyle = dark ? '#fb923c' : '#ea580c';
  ctx.beginPath();
  ctx.arc(est.x, est.y, 5, 0, Math.PI * 2);
  ctx.fill();
  ctx.restore();

  // Landmarks
  for (const lm of mcl.landmarks) {
    ctx.save();
    ctx.fillStyle = lm.color;
    ctx.beginPath();
    ctx.arc(lm.x, lm.y, 7, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = dark ? '#0c0c0e' : '#ffffff';
    ctx.lineWidth = 2;
    ctx.stroke();
    ctx.font = '600 11px "Paper Mono", monospace';
    ctx.fillStyle = dark ? '#e4e4e7' : '#18181b';
    ctx.fillText(lm.label, lm.x + 10, lm.y + 4);
    ctx.restore();
  }

  // True Robot (blue triangle honoring 2014 gobot)
  ctx.save();
  ctx.translate(mcl.robot.x, mcl.robot.y);
  ctx.rotate(mcl.robot.heading);
  ctx.fillStyle = dark ? '#38bdf8' : '#2563eb';
  ctx.strokeStyle = dark ? '#0c0c0e' : '#ffffff';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(14, 0);
  ctx.lineTo(-10, -8);
  ctx.lineTo(-6, 0);
  ctx.lineTo(-10, 8);
  ctx.closePath();
  ctx.fill();
  ctx.stroke();
  ctx.restore();
}

function renderSvgChart(
  svgId: string,
  values: number[],
  color: string,
  maxHint?: number,
): void {
  const svg = document.getElementById(svgId);
  if (!svg) return;
  const cw = 400;
  const ch = 140;
  const pad = 12;
  if (values.length < 2) {
    svg.innerHTML = `<text x="12" y="74" fill="currentColor" opacity="0.45" font-size="11" font-family="Paper Mono, monospace">Move &amp; sense to populate curve…</text>`;
    return;
  }
  const maxVal = Math.max(maxHint ?? 1, ...values);
  const pts = values.map((v, i) => {
    const x = pad + (i / (values.length - 1)) * (cw - pad * 2);
    const y = ch - pad - (v / maxVal) * (ch - pad * 2);
    return `${x.toFixed(1)},${y.toFixed(1)}`;
  });
  const area = `${pad},${ch - pad} ${pts.join(' ')} ${cw - pad},${ch - pad}`;
  svg.innerHTML = `
    <line x1="${pad}" y1="${ch - pad}" x2="${cw - pad}" y2="${ch - pad}" stroke="currentColor" opacity="0.18" />
    <line x1="${pad}" y1="${pad}" x2="${cw - pad}" y2="${pad}" stroke="currentColor" opacity="0.1" stroke-dasharray="3 3" />
    <polygon points="${area}" fill="${color}" opacity="0.12" />
    <polyline points="${pts.join(' ')}" fill="none" stroke="${color}" stroke-width="2" stroke-linejoin="round" stroke-linecap="round" />
    <text x="${cw - pad}" y="${pad + 10}" text-anchor="end" fill="currentColor" opacity="0.55" font-size="10" font-family="Paper Mono, monospace">max ${maxVal.toFixed(1)}</text>
  `;
}

function updateUI(): void {
  const latest: MCLMetrics = mcl.history[mcl.history.length - 1] ?? mcl.recordMetrics();
  (document.getElementById('stat-step')!).textContent = String(latest.step);
  (document.getElementById('stat-error')!).textContent = `${latest.errorPx.toFixed(1)} px`;
  (document.getElementById('stat-spread')!).textContent = `${latest.spreadPx.toFixed(1)} px`;
  (document.getElementById('stat-neff')!).textContent = `${latest.nEff.toFixed(0)} / ${mcl.particles.length}`;

  renderSvgChart('chart-error', mcl.history.map((h) => h.errorPx), '#38bdf8', 40);
  renderSvgChart('chart-neff', mcl.history.map((h) => h.nEff), '#f97316', mcl.particles.length);
  draw();
}

function pulseSense(): void {
  showSensePulse = true;
  if (sensePulseTimer) window.clearTimeout(sensePulseTimer);
  sensePulseTimer = window.setTimeout(() => {
    showSensePulse = false;
    draw();
  }, 550);
}

function moveAndFilter(turnRad: number, forwardPx: number): void {
  mcl.step(turnRad, forwardPx);
  pulseSense();
  updateUI();
}

/* ── Controls & Keyboard ──────────────────────────────────────────────────── */

document.getElementById('btn-up')?.addEventListener('click', () => moveAndFilter(0, 18));
document.getElementById('btn-down')?.addEventListener('click', () => moveAndFilter(0, -14));
document.getElementById('btn-left')?.addEventListener('click', () => moveAndFilter(-0.32, 8));
document.getElementById('btn-right')?.addEventListener('click', () => moveAndFilter(0.32, 8));

document.getElementById('btn-predict')?.addEventListener('click', () => {
  mcl.predict(0.15, 16);
  mcl.recordMetrics();
  updateUI();
});

document.getElementById('btn-sense')?.addEventListener('click', () => {
  mcl.sense();
  mcl.recordMetrics();
  pulseSense();
  updateUI();
});

document.getElementById('btn-resample')?.addEventListener('click', () => {
  mcl.resample();
  updateUI();
});

document.getElementById('btn-kidnap')?.addEventListener('click', () => {
  mcl.kidnap();
  updateUI();
});

document.getElementById('btn-reset')?.addEventListener('click', () => {
  mcl.resetParticles();
  updateUI();
});

const autoBtn = document.getElementById('btn-auto');
autoBtn?.addEventListener('click', () => {
  if (autoTimer) {
    window.clearInterval(autoTimer);
    autoTimer = null;
    autoBtn.classList.remove('is-active');
    autoBtn.textContent = 'Auto-Drive';
    return;
  }
  autoBtn.classList.add('is-active');
  autoBtn.textContent = 'Stop Auto-Drive';
  let tick = 0;
  autoTimer = window.setInterval(() => {
    tick++;
    const margin = 75;
    const nearEdge =
      mcl.robot.x < margin ||
      mcl.robot.x > W - margin ||
      mcl.robot.y < margin ||
      mcl.robot.y > H - margin;
    const turn = nearEdge ? 0.55 : Math.sin(tick * 0.25) * 0.22;
    moveAndFilter(turn, 15);
  }, 380);
});

/* Click on map to add landmark */
canvas.addEventListener('click', (e) => {
  const rect = canvas.getBoundingClientRect();
  const x = ((e.clientX - rect.left) / rect.width) * W;
  const y = ((e.clientY - rect.top) / rect.height) * H;
  const palette = ['#ec4899', '#14b8a6', '#eab308', '#8b5cf6', '#ef4444', '#22c55e'];
  if (mcl.landmarks.length >= 12) mcl.landmarks.shift();
  const n = mcl.landmarks.length + 1;
  mcl.landmarks.push({
    id: `L${n}`,
    label: `L${n}`,
    x,
    y,
    color: palette[n % palette.length],
  });
  draw();
});

/* Sliders */
function bindSlider(id: string, outId: string, fmt: (v: number) => string, apply: (v: number) => void): void {
  const input = document.getElementById(id) as HTMLInputElement;
  const out = document.getElementById(outId) as HTMLOutputElement;
  const sync = () => {
    const val = Number(input.value);
    out.textContent = fmt(val);
    apply(val);
    updateUI();
  };
  input.addEventListener('input', sync);
}

bindSlider('sl-particles', 'out-particles', (v) => `${v}`, (v) => mcl.resetParticles(v));
bindSlider('sl-motion', 'out-motion', (v) => `${v.toFixed(1)} px`, (v) => { mcl.config.forwardNoise = v; });
bindSlider('sl-sense', 'out-sense', (v) => `${v} px`, (v) => { mcl.config.senseNoise = v; });
bindSlider('sl-recovery', 'out-recovery', (v) => `${v}%`, (v) => { mcl.config.randomRecoveryRate = v / 100; });

window.addEventListener('keydown', (e) => {
  if (e.target instanceof HTMLInputElement || e.target instanceof HTMLTextAreaElement) return;
  if (['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight', ' '].includes(e.key)) {
    e.preventDefault();
  }
  if (e.key === 'ArrowUp' || e.key === 'w') moveAndFilter(0, 18);
  else if (e.key === 'ArrowDown' || e.key === 's') moveAndFilter(0, -14);
  else if (e.key === 'ArrowLeft' || e.key === 'a') moveAndFilter(-0.32, 8);
  else if (e.key === 'ArrowRight' || e.key === 'd') moveAndFilter(0.32, 8);
  else if (e.key === ' ') {
    mcl.sense();
    mcl.resample();
    pulseSense();
    updateUI();
  }
});

/* Mouse-tracking goker footer eyes */
const logo = document.querySelector('.goker-logo');
const leftPupil = logo?.querySelector('[data-pupil="left"]') as HTMLElement | null;
const rightPupil = logo?.querySelector('[data-pupil="right"]') as HTMLElement | null;

if (logo && leftPupil && rightPupil && !window.matchMedia('(prefers-reduced-motion: reduce)').matches) {
  const moveEye = (pupil: HTMLElement, ex: number, ey: number, mx: number, my: number) => {
    const angle = Math.atan2(my - ey, mx - ex);
    pupil.style.transform = `translate(${(Math.cos(angle) * 14).toFixed(1)}px, ${(Math.sin(angle) * 14).toFixed(1)}px)`;
  };
  window.addEventListener('pointermove', (e) => {
    const rect = logo.getBoundingClientRect();
    const mx = (e.clientX - rect.left) * (546.34 / rect.width);
    const my = (e.clientY - rect.top) * (278.08 / rect.height);
    moveEye(leftPupil, 74.3, 96.5, mx, my);
    moveEye(rightPupil, 195.1, 92.4, mx, my);
  }, { passive: true });
}

resizeCanvas();
window.addEventListener('resize', () => { resizeCanvas(); draw(); });
updateUI();
