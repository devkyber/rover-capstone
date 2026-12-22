// ESP frame in metres. +X is initial forward, +Y right and +Z up.
// No integration, map transform or interpolation of missing packets here.
const finite = Number.isFinite;
const fmt = (v, digits = 2) => finite(v) ? v.toFixed(digits) : '—';
const origin = [0, 0, 0];

export function scoutView(data, top = false) {
  const f = data?.flight, path = f?.path_xyz_m;
  const valid = Array.isArray(path) && path.length === 33 &&
    path.every(p => Array.isArray(p) && p.length === 3 && p.every(finite));
  const mode = valid ? (f.mode === 'jump' ? 'JUMP #' + f.jump_id : 'PREVIEW') : 'WAITING';
  const label = valid ? 'Est. landing   X ' + fmt(f.landing_xy_m?.[0]) +
    ' m   Y ' + fmt(f.landing_xy_m?.[1]) + ' m' :
    data ? data.prediction_status || 'Waiting for prediction' : 'Waiting for live Scout data';
  const metrics = valid ? [f.range_m, f.height_m, f.duration_s] : [];
  return { mode, label, metrics, points: valid ? path : [], top,
    az: data?.pose?.heading_deg, el: data?.pose?.elevation_deg };
}

function draw(canvas, view) {
  const g = canvas.getContext('2d');
  if (!g) return;
  const style = getComputedStyle(canvas);
  const color = key => style.getPropertyValue('--' + key).trim();
  const ink = color('fg'), dim = color('muted'), grid = color('border'),
    gold = color('accent'), blue = color('s1'), green = color('s3');
  const w = Math.max(252, canvas.clientWidth), h = 190;
  const dpr = Math.min(3, window.devicePixelRatio || 1);
  if (canvas.width !== Math.round(w*dpr)) canvas.width = Math.round(w*dpr);
  if (canvas.height !== Math.round(h*dpr)) canvas.height = Math.round(h*dpr);
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, w, h);
  g.lineJoin = g.lineCap = 'round';
  const line = (points, c, size = 1, dash = []) => {
    g.beginPath();
    points.forEach(([x, y], i) => i ? g.lineTo(x, y) : g.moveTo(x, y));
    g.setLineDash(dash); g.lineWidth = size; g.strokeStyle = c; g.stroke(); g.setLineDash([]);
  };
  const dot = ([x, y], r, c, fill = true) => {
    g.beginPath(); g.arc(x, y, r, 0, Math.PI * 2);
    g.lineWidth = 1.5; g.fillStyle = g.strokeStyle = c;
    if (fill) g.fill(); else g.stroke();
  };
  const text = (s, x, y, c = dim, px = 10, align = 'left') => {
    g.fillStyle = c; g.font = '600 ' + px + 'px ' + color('mono');
    g.textAlign = align; g.textBaseline = 'middle'; g.fillText(s, x, y);
  };
  function instrument(left, name, angle, pitch) {
    const x = left + 29, y = 28;
    const polar = (a, r) => [x + r*Math.cos(a), y + r*Math.sin(a)];
    const rad = a => (pitch ? -a : a-90)*Math.PI/180;
    dot([x,y], 20, grid, false);
    for (let a = 0; a < 360; a += 15)
      line([polar(rad(a), a%90 ? 17 : 14), polar(rad(a), 20)], a%90 ? grid : dim);
    if (pitch) line([[x-17,y],[x+17,y]], dim, 1, [2,3]);
    if (finite(angle)) {
      const a = rad(angle);
      line([polar(a,-8), polar(a,16)], gold, 2);
      line([polar(a-.32,10), polar(a,16), polar(a+.32,10)], gold, 2);
      dot([x,y], 2.5, ink);
    } else text('—', x, y, dim, 13, 'center');
    text(name, left+56, 18);
    text(finite(angle) ? fmt(angle,1) + '°' : '—', left+56, 36, ink, 16);
  }
  instrument(0, 'HEADING', view.az, false);
  instrument(w/2, 'ELEVATION', view.el, true);
  line([[w/2,10],[w/2,46]],grid);
  line([[0,56],[w,56]],grid);

  // Fit the whole path and its footprint, including a nonzero previous landing.
  const { points, top } = view;
  const project = ([x,y,z]) => top ? [y,-x] : [.8*x+.6*y, -.30*x+.40*y-.8660254*z];
  const span = Math.max(.05, ...points.flatMap(([x,y]) => [Math.abs(x),Math.abs(y)]));
  const step = points.length ? 10**Math.floor(Math.log10(span)) : 1;
  const spacing = span/step > 6 ? step*2 : span/step < 2 ? step/2 : step;
  const bounds = i => {
    const values = points.map(p => p[i]);
    return points.length ? [Math.floor(Math.min(0,...values)/spacing)-1,
                            Math.ceil(Math.max(0,...values)/spacing)+1] : [-3,3];
  };
  const [x0,x1] = bounds(0), [y0,y1] = bounds(1);
  const base = (i,j) => [i*spacing,j*spacing,0];
  const extent = [...points,base(x0,y0),base(x0,y1),base(x1,y0),base(x1,y1)].map(project);
  const us = extent.map(p => p[0]), vs = extent.map(p => p[1]);
  const minU = Math.min(...us), maxU = Math.max(...us), minV = Math.min(...vs), maxV = Math.max(...vs);
  const scale = Math.min((w-66)/(maxU-minU), 102/(maxV-minV));
  const xy = p => {
    const [u,v] = project(p);
    return [w/2 + scale*(u-(minU+maxU)/2), 123 + scale*(v-(minV+maxV)/2)];
  };
  for (let i=x0;i<=x1;i++) line([xy(base(i,y0)),xy(base(i,y1))],i ? grid : dim);
  for (let j=y0;j<=y1;j++) line([xy(base(x0,j)),xy(base(x1,j))],j ? grid : dim);
  const [fx,fy] = xy(base(x1,0)), [rx,ry] = xy(base(0,y1));
  text('+X',fx,fy-8,ink,10,'center');
  text('+Y',rx+5,ry+4,ink);
  const zero = xy(origin);
  dot(zero,3,ink,false);
  if (!top) {
    const up = [zero[0], Math.max(68,zero[1]-31)];
    line([zero,up],dim,1,[2,3]); text('Z',up[0]-8,up[1],dim);
  }
  if (!points.length) {
    text('NO PATH',8,71,dim);
    return;
  }
  const floor = points.map(([x,y]) => xy([x,y,0]));
  if (!top) {
    line(floor,blue,1.2,[3,3]);
    for (let i=4;i<32;i+=4) line([xy(points[i]),floor[i]],blue,1,[1,4]);
  }
  const curve = points.map(xy);
  line(curve,gold,2.5);
  dot(curve[0],4,blue);
  dot(curve[32],7,green,false); dot(curve[32],3.5,green);
  text('Grid ' + Number(spacing.toPrecision(3)) + ' m',7,70);
}

export class ScoutPlot {
  constructor(node) {
    this.node = node;
    this.canvas = node('plot');
    this.top = false;
    node('view').onclick = () => {
      this.top = !this.top;
      node('view').textContent = this.top ? 'TOP' : '3D';
      node('view').setAttribute('aria-pressed', String(this.top));
      this.key = null;
      this.refresh();
    };
  }

  update(data) {
    this.data = data;
    this.refresh();
  }

  refresh() {
    const view = scoutView(this.data, this.top);
    const key = JSON.stringify([view, this.canvas.clientWidth, document.documentElement.dataset.theme,
      document.body.dataset.theme, window.devicePixelRatio]);
    if (key === this.key) return;
    this.key = key;
    this.node('mode').textContent = view.mode;
    this.node('landing').textContent = view.label;
    ['range','peak','time'].forEach((name,i) => {
      const v = view.metrics[i];
      this.node(name).textContent = finite(v) ? fmt(v) + (i === 2 ? ' s' : ' m') : '—';
    });
    this.canvas.setAttribute('aria-label', 'Heading ' + fmt(view.az,1) +
      '°, elevation ' + fmt(view.el,1) + '°. ' + view.label);
    if (this.canvas.clientWidth) draw(this.canvas,view);
  }
}
