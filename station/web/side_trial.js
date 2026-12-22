import {hostPort} from './link.js';

const rover = '192.168.0.200';
const endpoint = 'http://127.0.0.1:8768/api/final-capture';
const id = key => document.getElementById(key);

export function matched(rows) {
  const ref = rows.filter(r => r.valid === '1').at(-1);
  if (!ref) return [];
  return rows.filter(r => r.valid === '1' && r.goal_x === ref.goal_x && r.goal_y === ref.goal_y &&
    r.goal_yaw === ref.goal_yaw && Math.hypot(r.start_x-ref.start_x, r.start_y-ref.start_y) <= .2 &&
    Math.cos(r.start_yaw-ref.start_yaw) >= Math.cos(Math.PI / 12));
}

export function summary(rows, mode) {
  const group = rows.filter(r => r.mode === mode);
  const ok = group.filter(r => r.success === '1');
  const mean = (set, key) => set.length ?
    (set.reduce((sum, r) => sum + Number(r[key]), 0) / set.length).toFixed(1) : '–';
  return [mode, group.length ? Math.round(ok.length*100/group.length)+'% ('+ok.length+'/'+group.length+')' : '–',
    mean(group,'stalled_s'), mean(ok,'arrival_s'), mean(group,'distance_m'), mean(group,'repeats')];
}

export class SideTrial {
  constructor(map, enabled) {
    this.enabled = enabled && ['localhost','127.0.0.1'].includes(location.hostname) &&
      ['8765','8766','8768'].includes(location.port);
    if (!this.enabled) return;
    this.map = map;
    this.button = id('ab-toggle');
    this.panel = id('ab-panel');
    this.button.onclick = () => {
      this.panel.hidden = !this.panel.hidden;
      this.button.setAttribute('aria-expanded', String(!this.panel.hidden));
      if (!this.panel.hidden) this.load('status');
    };
    for (const k of ['A','B','off']) id('ab-'+k).onclick = () => this.load(k);
    id('ab-repeat').onclick = () => {
      const r = this.data?.rows.at(-1);
      if (!r || !this.ready() || !this.data.next || !this.map.grid) return;
      const x = Number(r.goal_x), y = Number(r.goal_y);
      if (!this.map._insideGrid([x, y])) return;
      if (this.map._mission('goto', {x, y})) {
        this.sentUntil = Date.now()+3000;
        this.render();
      }
    };
    id('ab-export').onclick = () => {
      const rows = this.data.rows;
      if (!rows.length) return;
      const keys = Object.keys(rows[0]);
      const csv = [keys, ...rows.map(r => keys.map(k => r[k]))]
        .map(line => line.map(v => '"' + String(v).replaceAll('"','""') + '"').join(',')).join('\r\n');
      const a = document.createElement('a');
      a.href = URL.createObjectURL(new Blob([csv], {type:'text/csv'}));
      a.download = 'side_trials_'+this.data.session.slice(0,8)+'.csv';
      a.click();
      setTimeout(() => URL.revokeObjectURL(a.href), 3000);
    };
  }
  ready() {
    return this.live && this.data?.idle && !this.error && !this.setting && !(Date.now()<this.sentUntil)
      && Date.now()-this.last < 8000;
  }
  async load(mode) {
    if (this.setting || (mode === 'status' && this.polling)) return;
    const seq = this.seq = (this.seq || 0)+1;
    this.setting = mode !== 'status';
    this.polling = true;
    this.render();
    try {
      const res = await fetch(endpoint,{method:'POST',headers:{'Content-Type':'application/json'},
        body:JSON.stringify({rover,action:'ab_'+mode}),signal:AbortSignal.timeout(12000)});
      const data = await res.json();
      if (seq !== this.seq) return;
      if (!res.ok || !data.session) throw Error(data.error || 'A/B unavailable');
      this.data = data;
      this.last = Date.now();
      this.error = '';
    } catch (e) {
      if (seq === this.seq) this.error = e instanceof TypeError ? 'Check Station 8768' : e.message;
    } finally {
      if (seq === this.seq) {
        this.polling = this.setting = false;
        this.next = Date.now()+3000;
        this.render();
      }
    }
  }
  update(address, live) {
    if (!this.enabled) return;
    this.live = live && hostPort(address || '') === rover+':8000';
    this.button.hidden = hostPort(address || '') !== rover+':8000';
    if (this.button.hidden) { this.panel.hidden = true; return; }
    if (!this.panel.hidden || this.data?.next || this.data?.running) {
      if (Date.now() >= this.next && !this.polling) this.load('status');
      this.render();
    }
  }
  render() {
    const d = this.data, rows = d?.rows || [], last = rows.at(-1);
    const mode = d?.running || d?.next;
    this.button.textContent = mode ? 'A/B · '+mode : 'A/B';
    for (const k of ['A','B','off']) {
      const b = id('ab-'+k);
      b.disabled = k === 'off' ? !d?.next || this.setting : !this.ready();
      b.classList.toggle('on',mode === k);
    }
    const repeat = id('ab-repeat');
    repeat.hidden = !last;
    repeat.disabled = !this.ready() || !d?.next || !this.map.nav?.mission?.drive_ready ||
      !this.map.nav.mission.nav_ready || !this.map.grid;
    if (last) repeat.textContent = 'GO SAME · '+last.goal_x+', '+last.goal_y;
    id('ab-export').disabled = !last;
    id('ab-info').textContent = this.error || (this.setting ? 'Setting…' : !d ? 'Checking…' :
      d.running ? 'Recording '+d.running : d.next ? d.next+' · next GO TO · 2 min limit' :
        last ? 'Last '+last.mode+' · '+last.end+(last.valid==='1'?'':' · excluded') : 'Choose A or B, then GO TO');
    if (this.shown !== rows && d) {
      this.shown = rows;
      const same = matched(rows);
      id('ab-table').hidden = !last;
      for (const k of ['A','B']) id('ab-row-'+k).replaceChildren(...summary(same,k).map(v=>{
        const td = document.createElement('td'); td.textContent = v; return td;
      }));
    }
  }
}
