import { RoverLink } from './link.js';
import { clamp, fitCanvas } from './util.js';

const STALE_MS = 1500;
const TERRAIN_LABEL = {
  clear: 'Floor observed', ramp: 'Ramp', steep_grade: 'Steep slope',
  riser: 'Riser', obstacle: 'Obstacle', leg_like: 'Leg-like obstacle',
  drop: 'Drop', unobserved_edge: 'Unobserved edge', unobserved: 'Floor unobserved',
};

function terrainText(terrain) {
  const label = terrain && TERRAIN_LABEL[terrain.kind];
  if (typeof label !== 'string') return '';
  if (Number.isFinite(terrain.slope_deg)) return `${label} ${terrain.slope_deg}°`;
  if (Number.isFinite(terrain.hazard_x)) return `${label} ${terrain.hazard_x.toFixed(2)} m ahead`;
  return label;
}

export class DepthView {
  constructor(canvas, status) {
    this.canvas = canvas;
    this.status = status;
    this.frame = null;
    this.yaw = -0.43;
    this.pitch = 0.43;
    this.distance = 3.9;
    this.offline = 'Waiting for D455 depth';
    this.link = new RoverLink({ channel: 'depth', policy: { ping_interval_ms: 250 },
      onHello: () => {}, onTelemetry: () => {}, onDepth: frame => this.receive(frame),
      onStatus: state => {
        if (state !== 'connected') this.frame = null;
        this.draw();
      } });

    canvas.addEventListener('pointerdown', event => {
      canvas.setPointerCapture(event.pointerId);
      this.drag = [event.clientX, event.clientY];
    });
    canvas.addEventListener('pointermove', event => {
      if (!this.drag || !canvas.hasPointerCapture(event.pointerId)) return;
      this.yaw += (event.clientX - this.drag[0]) * 0.009;
      this.pitch = clamp(this.pitch + (event.clientY - this.drag[1]) * 0.009, -0.45, 1.4);
      this.drag = [event.clientX, event.clientY];
      this.draw();
    });
    canvas.addEventListener('lostpointercapture', () => { this.drag = null; });
    canvas.addEventListener('wheel', event => {
      event.preventDefault();
      this.distance = clamp(this.distance * Math.exp(event.deltaY * 0.001), 1.7, 9);
      this.draw();
    }, { passive: false });
    new ResizeObserver(() => this.draw()).observe(canvas);
  }

  setAddress(address) {
    if (address === this.link.address) { this.draw(); return; }
    this.frame = null;
    if (address) this.link.connect(address);
    else this.link.disconnect();
    this.draw();
  }

  receive(message) {
    const { points, xyz_cm: data, floor_z: floor } = message;
    if (!Number.isInteger(points) || points < 0 || points > 2400 || !Number.isFinite(floor)
        || typeof data !== 'string' || data.length !== points * 8) return;
    let xyz;
    try { xyz = new DataView(Uint8Array.from(atob(data), value => value.charCodeAt(0)).buffer); }
    catch { return; }
    if (xyz.byteLength !== points * 6) return;
    this.frame = { points, xyz, floor, obstacles: message.obstacles, drops: message.drops,
      terrain: terrainText(message.terrain),
      received: performance.now() };
    clearTimeout(this.staleTimer);
    this.staleTimer = setTimeout(() => this.draw(), STALE_MS + 10);
    this.draw();
  }

  draw() {
    if (this.canvas.hidden) return;
    const { g, w, h } = fitCanvas(this.canvas);
    if (w < 1 || h < 1) return;
    g.fillStyle = '#0d1724';
    g.fillRect(0, 0, w, h);
    const frame = this.frame && performance.now() - this.frame.received < STALE_MS ? this.frame : null;
    this.status.textContent = frame
      ? [`D455 LIVE · ${frame.points.toLocaleString()} POINTS`, frame.terrain].filter(Boolean).join(' · ')
      : this.offline;
    const floor = frame?.floor ?? -0.1;
    const cy = Math.cos(this.yaw), sy = Math.sin(this.yaw);
    const cp = Math.cos(this.pitch), sp = Math.sin(this.pitch);
    const zoom = Math.min(w, h) * 0.98;
    const project = (x, y, z) => {
      const forward = (x - 1.4) * cy + y * sy;
      const right = (x - 1.4) * sy - y * cy;
      const up = z - 0.19;
      const depth = this.distance + forward * cp - up * sp;
      if (depth < 0.2) return null;
      return [w / 2 + right * zoom / depth, h * 0.5 - (forward * sp + up * cp) * zoom / depth];
    };
    const line = (a, b) => {
      const p = project(...a), q = project(...b);
      if (!p || !q) return;
      g.moveTo(...p);
      g.lineTo(...q);
    };
    g.strokeStyle = '#263b4c';
    g.beginPath();
    for (let x = 0; x <= 4; x += 0.5) line([x, -2, floor], [x, 2, floor]);
    for (let y = -2; y <= 2; y += 0.5) line([0, y, floor], [4, y, floor]);
    g.stroke();
    g.strokeStyle = '#548eac';
    g.beginPath();
    line([0, 0, floor], [4, 0, floor]);
    g.stroke();
    const rover = project(0, 0, floor);
    if (rover) {
      g.fillStyle = '#afdef1';
      g.fillRect(rover[0] - 3, rover[1] - 3, 6, 6);
      g.font = '11px sans-serif';
      g.fillText('ROVER', rover[0] + 7, rover[1] + 3);
    }
    if (!frame) return;

    const buckets = ['#36576a', '#48788e', '#68aabd', '#83d7da', '#c1f2d8'];
    for (let i = 0; i < frame.xyz.byteLength; i += 6) {
      const x = frame.xyz.getInt16(i, true) / 100;
      const y = frame.xyz.getInt16(i + 2, true) / 100;
      const z = frame.xyz.getInt16(i + 4, true) / 100;
      const p = project(x, y, z);
      if (!p) continue;
      g.fillStyle = buckets[clamp(Math.floor((z - floor) * 4) + 1, 0, buckets.length - 1)];
      g.fillRect(p[0], p[1], 2.2, 2.2);
    }
    for (const [marks, color, z] of [[frame.obstacles, '#ffb765', floor + .045],
                                    [frame.drops, '#ff6e80', floor]]) {
      g.fillStyle = color;
      if (!Array.isArray(marks)) continue;
      for (const mark of marks) {
        if (!Array.isArray(mark) || !Number.isFinite(mark[0]) || !Number.isFinite(mark[1])) continue;
        const p = project(mark[0], mark[1], z);
        if (p) g.fillRect(p[0] - 2, p[1] - 2, 4, 4);
      }
    }
  }
}
