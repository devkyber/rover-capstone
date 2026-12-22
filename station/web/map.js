// MAP · AUTONOMY panel: occupancy grid, planned path, mission controls.
//
// Data (station_autonomy.py on the rover):
//   {type:'map'}    grid codes 0 unknown, 1 free, 2 occupied, 3 uncertain (base64)
//   {type:'plan'}   planned path, map frame
//   {type:'world'}  simulation only: true walls in the start frame
//   telemetry.nav   pose in the map, mission summary, simulation truth
// Map frame: x right, y up on screen (top view), metres. The map starts at
// the rover's start pose, so the simulation's start frame overlays it.
//
// Clicks: GO TO mode sends one goal; PATROL mode collects waypoints until
// START PATROL. Wheel zooms, drag pans, FIT resets the view.

import { $, colors, fitCanvas, niceStep } from './util.js';

const FOOT = [0.21, 0.26];          // half length, half width (nav2.yaml footprint)

function missionDetail(m) {
  const parts = [];
  if (m.estop) parts.push('E-STOP');
  if (m.detail) parts.push(m.detail);
  // A terminal pilot state can overwrite the reason retained by the mission.
  if (m.pilot_reason && m.pilot_reason !== m.detail &&
      (!m.detail || ['EXPLORE', 'GOTO', 'RETURN', 'PATROL'].includes(m.state))) {
    parts.push(m.pilot_reason);
  }
  if (m.drive_ready != null) parts.push(m.drive_ready ? 'Drive ready' : 'Drive unavailable');
  if (m.nav_ready != null) parts.push(m.nav_ready ? 'Nav ready' : 'Nav waiting · Check scan and odometry');
  if (!m.nav_ready && Number.isFinite(m.scan_age_s)) parts.push(`Scan age ${m.scan_age_s.toFixed(2)} s`);
  if (m.depth_movers > 0) parts.push(`Depth tracks ${m.depth_movers}`);
  return parts.join(' · ') || 'Waiting for mission status';
}

export class MapPanel {
  constructor({ send, canControl, isLive }) {
    this.send = send;
    this.canControl = canControl;
    this.isLive = isLive;
    this.canvas = $('map');
    this.grid = null;               // {w, h, res, origin, image}
    this.plan = [];
    this.world = null;
    this.nav = null;
    this.explorePendingUntil = 0;
    this.mode = 'goto';             // 'goto' | 'patrol'
    this.patrol = [];
    this.view = null;               // {cx, cy, s} when the operator zoomed/panned
    this.trail = [];
    this.dirty = true;
    this._hover = null;
    this._bind();
  }

  // ── data ─────────────────────────────────────────────────────────
  onMessage(msg) {
    if (msg.type === 'map') this._setGrid(msg);
    else if (msg.type === 'plan') this.plan = Array.isArray(msg.points) ? msg.points : [];
    else if (msg.type === 'world') this.world = Array.isArray(msg.segments) ? msg : null;
    this._show(true);
    this.dirty = true;
  }

  onTelemetry(nav) {
    if (!nav) {
      if (this.nav || this.grid) this.reset();
      else this._show(false);
      return;
    }
    // Mission and sim summaries come 4 times a second; keep the last between them.
    const prev = this.nav || {};
    this.nav = { ...nav, mission: 'mission' in nav ? nav.mission : prev.mission,
                 sim: 'sim' in nav ? nav.sim : prev.sim };
    if (this.nav.mission?.state === 'EXPLORE') this.explorePendingUntil = 0;
    this._show(true);
    const p = nav.pose;
    if (p) {
      const last = this.trail.at(-1);
      if (!last || Math.hypot(p[0] - last[0], p[1] - last[1]) > 0.03) {
        this.trail.push([p[0], p[1]]);
        if (this.trail.length > 4000) this.trail.splice(0, 1000);
      }
    }
    this._readouts();
    this.dirty = true;
  }

  reset() {
    this.explorePendingUntil = 0;
    this.grid = null; this.plan = []; this.world = null; this.nav = null; this.trail = []; this.patrol = [];
    this.view = null; this._lastView = null; this.targetNoteUntil = 0; this._hover = null;
    this._setMode('goto');
    this._show(false);
  }

  waitForLink() {
    this._show(true);
    this.refreshControls();
    this.dirty = true;
  }

  _show(on) {
    const row = $('autonomy-row');
    if (row.hidden === !on) return;
    row.hidden = !on;
    window.dispatchEvent(new Event('resize'));
  }

  _setGrid(msg) {
    const bytes = Uint8Array.from(atob(msg.data), c => c.charCodeAt(0));
    if (bytes.length !== msg.w * msg.h) return;
    const off = document.createElement('canvas');
    off.width = msg.w; off.height = msg.h;
    const g = off.getContext('2d');
    const img = g.createImageData(msg.w, msg.h);
    const dark = document.documentElement.dataset.theme !== 'light';
    const pal = dark
      ? [[0, 0, 0, 0], [58, 62, 70, 255], [240, 240, 240, 255], [110, 110, 120, 255]]
      : [[0, 0, 0, 0], [255, 255, 255, 255], [20, 20, 20, 255], [150, 150, 150, 255]];
    for (let y = 0; y < msg.h; y++) {
      const row = (msg.h - 1 - y) * msg.w;           // grid row 0 is the bottom (y up)
      for (let x = 0; x < msg.w; x++) {
        const c = pal[bytes[y * msg.w + x]] || pal[0];
        const i = (row + x) * 4;
        img.data[i] = c[0]; img.data[i + 1] = c[1]; img.data[i + 2] = c[2]; img.data[i + 3] = c[3];
      }
    }
    g.putImageData(img, 0, 0);
    this.grid = { w: msg.w, h: msg.h, res: msg.res, origin: msg.origin, image: off, bytes };
  }

  // ── view transform ───────────────────────────────────────────────
  _fit(w, h) {
    let x0 = -1, x1 = 1, y0 = -1, y1 = 1;
    const grow = (x, y) => { x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y); };
    if (this.grid) {
      const g = this.grid;
      // Bounds of the known cells only: SLAM grids carry unknown margins.
      let gx0 = g.w, gx1 = -1, gy0 = g.h, gy1 = -1;
      for (let y = 0; y < g.h; y += 2) for (let x = 0; x < g.w; x += 2) {
        if (g.bytes[y * g.w + x]) { if (x < gx0) gx0 = x; if (x > gx1) gx1 = x; if (y < gy0) gy0 = y; if (y > gy1) gy1 = y; }
      }
      if (gx1 >= 0) { grow(g.origin[0] + gx0 * g.res, g.origin[1] + gy0 * g.res); grow(g.origin[0] + (gx1 + 1) * g.res, g.origin[1] + (gy1 + 1) * g.res); }
    }
    if (this.world && $('map-truth').checked) for (const s of this.world.segments) { grow(s[0], s[1]); grow(s[2], s[3]); }
    const p = this.nav?.pose; if (p) grow(p[0], p[1]);
    const s = Math.min(w / (x1 - x0), h / (y1 - y0)) / 1.08;
    return { cx: (x0 + x1) / 2, cy: (y0 + y1) / 2, s };
  }

  _toScreen(v, w, h) { return [x => w / 2 + (x - v.cx) * v.s, y => h / 2 - (y - v.cy) * v.s]; }

  _toWorld(px, py) {
    const v = this._lastView; if (!v) return null;
    return [v.cx + (px - v.w / 2) / v.s, v.cy - (py - v.h / 2) / v.s];
  }

  _insideGrid([x, y]) {
    if (!this.grid || !Number.isFinite(x) || !Number.isFinite(y)) return false;
    const { w, h, res, origin } = this.grid;
    return x >= origin[0] && x < origin[0] + w * res && y >= origin[1] && y < origin[1] + h * res;
  }

  // ── drawing ──────────────────────────────────────────────────────
  draw() {
    if ($('autonomy-row').hidden || !this.dirty) return;
    this.dirty = false;
    const { g, w, h } = fitCanvas(this.canvas);
    if (w < 40 || h < 40) return;
    const v = this.view || this._fit(w, h);
    this._lastView = { ...v, w, h };
    const [X, Y] = this._toScreen(v, w, h);
    const truth = $('map-truth').checked;

    // Grid lines every nice step.
    const step = niceStep(Math.max(w, h) / v.s / 10);
    g.strokeStyle = colors.grid; g.lineWidth = 1; g.beginPath();
    const xa = v.cx - w / 2 / v.s, xb = v.cx + w / 2 / v.s, ya = v.cy - h / 2 / v.s, yb = v.cy + h / 2 / v.s;
    for (let x = Math.ceil(xa / step) * step; x < xb; x += step) { g.moveTo(Math.round(X(x)) + 0.5, 0); g.lineTo(Math.round(X(x)) + 0.5, h); }
    for (let y = Math.ceil(ya / step) * step; y < yb; y += step) { g.moveTo(0, Math.round(Y(y)) + 0.5); g.lineTo(w, Math.round(Y(y)) + 0.5); }
    g.stroke();

    if (this.grid) {
      const m = this.grid;
      g.imageSmoothingEnabled = false;
      g.drawImage(m.image, X(m.origin[0]), Y(m.origin[1] + m.h * m.res), m.w * m.res * v.s, m.h * m.res * v.s);
    }

    const nav = this.nav || {};
    const sim = nav.sim;
    if (truth && this.world) {                       // true walls, thin
      g.strokeStyle = colors.s2; g.globalAlpha = 0.55; g.lineWidth = 1.5; g.beginPath();
      for (const s of this.world.segments) { g.moveTo(X(s[0]), Y(s[1])); g.lineTo(X(s[2]), Y(s[3])); }
      g.stroke(); g.globalAlpha = 1;
    }
    if (truth && sim?.people) {
      g.fillStyle = colors.warn;
      for (const [px, py, r] of sim.people) { g.beginPath(); g.arc(X(px), Y(py), Math.max(3, r * v.s), 0, 2 * Math.PI); g.fill(); }
    }

    // Trail, plan, goals.
    const poly = (pts, color, width, dash = []) => {
      if (pts.length < 2) return;
      g.strokeStyle = color; g.lineWidth = width; g.setLineDash(dash); g.beginPath();
      g.moveTo(X(pts[0][0]), Y(pts[0][1]));
      for (const p of pts.slice(1)) g.lineTo(X(p[0]), Y(p[1]));
      g.stroke(); g.setLineDash([]);
    };
    poly(this.trail, colors.muted, 1.5);
    const mission = nav.mission || {};
    if (this.isLive() && ['GOTO', 'PATROL', 'EXPLORE', 'RETURN'].includes(mission.state)) poly(this.plan, colors.s1, 2.5);
    const dot = (p, color, r, label) => {
      g.fillStyle = color; g.beginPath(); g.arc(X(p[0]), Y(p[1]), r, 0, 2 * Math.PI); g.fill();
      if (label) { g.fillStyle = colors.fg; g.font = '11px sans-serif'; g.fillText(label, X(p[0]) + r + 2, Y(p[1]) - r); }
    };
    for (const f of mission.frontiers || []) dot(f, colors.s3, 3);
    for (const b of mission.blacklist || []) { g.strokeStyle = colors.warn; g.lineWidth = 2; const x = X(b[0]), y = Y(b[1]);
      g.beginPath(); g.moveTo(x - 4, y - 4); g.lineTo(x + 4, y + 4); g.moveTo(x + 4, y - 4); g.lineTo(x - 4, y + 4); g.stroke(); }
    (mission.waypoints || []).forEach((p, i) => dot(p, i === mission.index ? colors.accent : colors.s4, 4, String(i + 1)));
    this.patrol.forEach((p, i) => dot(p, colors.s4, 5, 'P' + (i + 1)));
    if (mission.home) dot(mission.home, colors.s2, 4, 'HOME');
    if (mission.goal) {
      const x = X(mission.goal[0]), y = Y(mission.goal[1]);
      g.strokeStyle = colors.accent; g.lineWidth = 2; g.beginPath(); g.arc(x, y, 8, 0, 2 * Math.PI); g.stroke();
    }

    // True pose (outline) and estimated pose (filled).
    if (truth && sim?.truth) this._rover(g, X, Y, v.s, sim.truth, colors.s2, false);
    if (nav.pose) this._rover(g, X, Y, v.s, nav.pose, colors.accent, true);

    g.fillStyle = colors.muted; g.font = '11px sans-serif';
    g.fillText(`grid ${step} m`, 6, h - 6);
    if (this._hover) g.fillText(`(${this._hover[0].toFixed(2)}, ${this._hover[1].toFixed(2)})`, 6, 14);
    if (!this.grid) { g.textAlign = 'center'; g.fillText('Waiting for the SLAM map', w / 2, h / 2); g.textAlign = 'start'; }
  }

  _rover(g, X, Y, s, pose, color, filled) {
    const [x, y, yaw] = pose;
    const c = Math.cos(yaw), sn = Math.sin(yaw);
    const pts = [[FOOT[0], FOOT[1]], [-FOOT[0], FOOT[1]], [-FOOT[0], -FOOT[1]], [FOOT[0], -FOOT[1]]]
      .map(([a, b]) => [X(x + c * a - sn * b), Y(y + sn * a + c * b)]);
    g.beginPath(); pts.forEach((p, i) => i ? g.lineTo(...p) : g.moveTo(...p)); g.closePath();
    g.lineWidth = 2; g.strokeStyle = color;
    if (filled) { g.globalAlpha = 0.35; g.fillStyle = color; g.fill(); g.globalAlpha = 1; }
    g.stroke();
    g.beginPath(); g.moveTo(X(x), Y(y)); g.lineTo(X(x + c * FOOT[0] * 1.6), Y(y + sn * FOOT[0] * 1.6)); g.stroke();
  }

  // ── readouts ─────────────────────────────────────────────────────
  _readouts() {
    const nav = this.nav || {};
    const m = nav.mission;
    setText('m-area', m?.free_m2 != null ? m.free_m2.toFixed(1) + ' m²' : '--');
    setText('m-goals', m ? `${m.reached ?? 0} / ${m.failed ?? 0}` : '--');
    setText('m-elapsed', m?.elapsed_s != null ? fmtTime(m.elapsed_s) : '--');
    const sim = nav.sim;
    $('m-sim').hidden = !sim;
    if (sim) {
      setText('m-contacts', String(sim.contacts) + (sim.in_contact ? ' (now)' : ''));
      $('m-contacts').classList.toggle('warn', sim.contacts > 0);
      const err = nav.pose && sim.truth ? Math.hypot(nav.pose[0] - sim.truth[0], nav.pose[1] - sim.truth[1]) : null;
      setText('m-poserr', err != null ? (err * 100).toFixed(1) + ' cm' : '--');
      setText('m-clear', sim.min_clearance != null ? sim.min_clearance.toFixed(2) + ' m' : '--');
      setText('m-dist', sim.distance != null ? sim.distance.toFixed(1) + ' m' : '--');
    }
    const ev = (m?.events || []).slice().reverse().join('\n');
    if ($('mission-events').textContent !== ev) $('mission-events').textContent = ev;
    $('m-pause').textContent = m?.state === 'PAUSED' ? 'RESUME' : 'PAUSE';
    $('m-patrol-start').textContent = `START PATROL (${this.patrol.length})`;
    this.refreshControls();
  }

  refreshControls() {
    const live = this.isLive(), can = this.canControl && live;
    const m = this.nav?.mission;
    const state = !live ? 'NO LINK' : m?.state || (this.nav?.map ? 'NO MISSION' : 'NO AUTONOMY');
    const chip = $('mission-chip');
    const label = state === 'RETURN' ? 'RETURN HOME' : state;
    if (chip.textContent !== label) { chip.textContent = label; this.dirty = true; }
    chip.className = 'chip ' + ({ EXPLORE: 'info', GOTO: 'info', PATROL: 'info', RETURN: 'info', DONE: 'good',
      PAUSED: 'warn', FAILED: 'bad', 'NO LINK': 'bad' }[state] || 'idle');
    setText('mission-detail', !live ? 'Waiting for live rover telemetry'
      : m ? missionDetail(m) : 'Mission manager not running');
    $('m-explore').disabled = !can || this._exploring();
    for (const id of ['m-home', 'm-pause', 'm-cancel']) $(id).disabled = !can;
    for (const id of ['m-goto', 'm-patrol']) $(id).disabled = !can || !this.grid;
    $('m-patrol-start').disabled = !can || !this.grid || this.patrol.length === 0;
    setText('map-note', !live ? (this.grid ? 'Last received map' : '') : !this.canControl ? 'Monitor view'
      : !this.grid ? 'Waiting for the SLAM map'
      : performance.now() < (this.targetNoteUntil || 0) ? 'Choose a point inside the SLAM map'
      : this.mode === 'goto' ? 'Click a destination on the map' : 'Click to add a waypoint');
  }

  // ── input ────────────────────────────────────────────────────────
  _exploring() {
    return this.nav?.mission?.state === 'EXPLORE' || performance.now() < this.explorePendingUntil;
  }

  _mission(action, extra = {}) {
    if (!this.canControl || !this.isLive() || (action === 'explore' && this._exploring())) return false;
    const sent = this.send({ type: 'mission', action, ...extra });
    if (sent && action === 'explore') {
      // Cover double clicks before the next 4 Hz mission summary arrives.
      this.explorePendingUntil = performance.now() + 750;
      this.refreshControls();
    }
    return sent;
  }

  _setMode(mode) {
    this.mode = mode;
    $('m-goto').classList.toggle('on', mode === 'goto');
    $('m-patrol').classList.toggle('on', mode === 'patrol');
    $('m-patrol-start').hidden = mode !== 'patrol';
    $('m-patrol-clear').hidden = mode !== 'patrol';
    this._readouts(); this.dirty = true;
  }

  _bind() {
    $('m-explore').addEventListener('click', () => this._mission('explore'));
    $('m-home').addEventListener('click', () => this._mission('home'));
    $('m-cancel').addEventListener('click', () => this._mission('cancel'));
    $('m-pause').addEventListener('click', () => this._mission(this.nav?.mission?.state === 'PAUSED' ? 'resume' : 'pause'));
    $('m-goto').addEventListener('click', () => this._setMode('goto'));
    $('m-patrol').addEventListener('click', () => this._setMode('patrol'));
    $('m-patrol-start').addEventListener('click', () => {
      if (!this.patrol.length) return;
      if (this.patrol.some(p => !this._insideGrid(p))) {
        this.targetNoteUntil = performance.now() + 2500;
        this.refreshControls();
        return;
      }
      if (this._mission('patrol', { points: this.patrol, loop: $('m-loop').checked })) {
        this.patrol = []; this._setMode('goto');
      }
    });
    $('m-patrol-clear').addEventListener('click', () => { this.patrol = []; this._readouts(); this.dirty = true; });
    $('map-fit').addEventListener('click', () => { this.view = null; this.dirty = true; });
    $('map-truth').addEventListener('change', () => { this.dirty = true; });

    let drag = null;
    const c = this.canvas;
    c.addEventListener('pointerdown', e => { drag = { x: e.offsetX, y: e.offsetY, moved: false, view: { ...(this.view || this._lastView) } }; c.setPointerCapture(e.pointerId); });
    c.addEventListener('pointermove', e => {
      this._hover = this._toWorld(e.offsetX, e.offsetY); this.dirty = true;
      if (!drag) return;
      const dx = e.offsetX - drag.x, dy = e.offsetY - drag.y;
      if (Math.hypot(dx, dy) > 4) drag.moved = true;
      if (drag.moved && drag.view) this.view = { cx: drag.view.cx - dx / drag.view.s, cy: drag.view.cy + dy / drag.view.s, s: drag.view.s };
    });
    c.addEventListener('pointerup', e => {
      const click = drag && !drag.moved;
      drag = null;
      if (!click) return;
      const p = this._toWorld(e.offsetX, e.offsetY);
      if (!p) return;
      const pt = [Math.round(p[0] * 100) / 100, Math.round(p[1] * 100) / 100];
      if (!this.canControl || !this.isLive()) return;
      if (!this._insideGrid(pt)) {
        this.targetNoteUntil = performance.now() + 2500;
        this._readouts();
        return;
      }
      this.targetNoteUntil = 0;
      if (this.mode === 'goto') this._mission('goto', { x: pt[0], y: pt[1] });
      else { this.patrol.push(pt); this._readouts(); }
      this.dirty = true;
    });
    c.addEventListener('pointerleave', () => { this._hover = null; this.dirty = true; });
    c.addEventListener('wheel', e => {
      e.preventDefault();
      const v = this.view || this._lastView; if (!v) return;
      const p = this._toWorld(e.offsetX, e.offsetY);
      const k = Math.exp(-e.deltaY * 0.0015);
      const s = Math.min(400, Math.max(5, v.s * k));
      this.view = { s, cx: p[0] - (e.offsetX - this._lastView.w / 2) / s, cy: p[1] + (e.offsetY - this._lastView.h / 2) / s };
      this.dirty = true;
    }, { passive: false });
    this._setMode('goto');
  }
}

function setText(id, text) { const el = $(id); if (el && el.textContent !== text) el.textContent = text; }
function fmtTime(s) { const m = Math.floor(s / 60); return `${m}:${String(Math.floor(s % 60)).padStart(2, '0')}`; }
