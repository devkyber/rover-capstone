import {hostPort} from './link.js';

const captureHosts = ['192.168.0.200', '192.168.50.243'];
const endpoint = 'http://127.0.0.1:8768/api/final-capture';
const active = s => ['starting', 'recording', 'saving'].includes(s?.phase);

export function label(s) {
  if (!s) return 'Checking Jetson…';
  const name = s.name || '';
  const disk = Math.floor(s.free_gb) + ' GB free';
  switch (s.phase) {
    case 'starting': return 'STARTING · ' + name + ' · Wait for REC';
    case 'recording': return ['REC', name, s.seconds + ' s', s.mb + ' MB',
      s.video_ok ? 'MP4' : 'Check MP4', s.scout_ok ? 'Scout' : 'Scout gap',
      s.cpu_pct != null && 'CPU ' + s.cpu_pct + '%', s.load, disk].filter(Boolean).join(' · ');
    case 'saving': return 'SAVING · ' + name;
    case 'saved':
    case 'check':
      return [s.phase.toUpperCase(), name, 'RGB / Depth ' + s.frames.join(' / '),
        s.video_bytes ? 'MP4' : 'No MP4', 'Scout ' + s.scout_raw, ...(s.warnings || []), disk].join(' · ');
    case 'error': return 'CHECK · ' + name + ' · ' + s.error;
    default: return 'RGB + Depth · MP4 · LiDAR / SLAM · Navigation · Scout · ' + disk;
  }
}

export class FinalCapture {
  constructor(enabled) {
    this.enabled = enabled && ['localhost', '127.0.0.1'].includes(location.hostname)
      && ['8765', '8766', '8768'].includes(location.port);
    if (!this.enabled) return;
    this.root = document.getElementById('final-capture');
    this.start = this.root.querySelector('[data-final-start]');
    this.stop = this.root.querySelector('[data-final-stop]');
    this.note = this.root.querySelector('output');
    this.start.onclick = () => this.request('start');
    this.stop.onclick = () => this.request('stop');
    this.next = 0;
  }

  async request(action) {
    const rover = this.rover;
    if (!rover) return;
    if ((action === 'start' && this.start.disabled)
        || (action === 'stop' && this.stop.disabled)) return;
    if (this.pending) {
      if (this.pending === 'status' && action !== 'status') this.queued = action;
      return;
    }
    this.pending = action;
    this.render();
    try {
      const response = await fetch(endpoint, {
        method: 'POST', headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({action, rover, token: this.state?.token}),
        signal: AbortSignal.timeout(16000),
      });
      const s = await response.json();
      if (rover !== this.rover) return;
      if (!response.ok || !s.phase) throw new Error(s.error || 'Check Jetson');
      this.state = s;
      this.error = '';
    } catch (e) {
      if (rover === this.rover)
        this.error = e instanceof TypeError ? 'Open Final Station on port 8768' : e.message;
    } finally {
      this.pending = '';
      this.next = rover !== this.rover ? 0 :
        Date.now() + (this.error ? 5000 : active(this.state) ? 1500 : 12000);
      const queued = this.queued;
      this.queued = '';
      this.render();
      if (queued && rover === this.rover) this.request(queued);
    }
  }

  render() {
    const s = this.state;
    const changing = !!this.queued || (!!this.pending && this.pending !== 'status');
    this.start.disabled = !this.live || !s || changing || !!this.error ||
      active(s) || this.busy || s.free_gb < 25;
    this.stop.disabled = !active(s) || s.phase === 'saving' || changing;
    const text = this.error || (this.pending === 'start' ? 'START REQUESTED…' :
      this.pending === 'stop' ? 'STOP REQUESTED…' : label(s));
    const warn = this.error || ['check', 'error'].includes(s?.phase) ||
      (s?.phase === 'recording' && (!s.video_ok || !s.scout_ok || !!s.load));
    this.note.dataset.tone = warn ? 'warn' : active(s) ? 'active' : 'idle';
    const hint = !active(s) && this.busy ? ' · Finish video-only recording first' :
      !active(s) && s?.free_gb < 25 ? ' · Need 25 GB' : '';
    const running = active(s) || this.pending === 'start';
    this.root.dataset.running = String(running);
    this.stop.hidden = !running;
    const info = [s?.path, text + hint].filter(Boolean).join(' · ');
    this.start.title = 'RGB + Depth · MP4 · Navigation · Scout · HOME unchanged\n' + info;
    this.note.title = info;
    const short = this.error ? 'CHECK LINK' : this.pending === 'start' ? 'STARTING…' :
      this.pending === 'stop' ? 'SAVING…' : s?.phase === 'recording' ?
        ['REC', s.seconds + 's', s.load && 'LOAD!', !s.video_ok && 'MP4?', !s.scout_ok && 'SCOUT?'].filter(Boolean).join(' ') :
        running ? s.phase.toUpperCase() + '…' : s?.free_gb < 25 ? 'NEED 25 GB' :
        s?.phase === 'error' ? 'CHECK' : s?.phase === 'check' && s.load?.startsWith('FINAL REC stopped') ?
          'REC STOP · LOAD' : s?.phase === 'check' ? 'CHECK ' + s.name.split('_').pop() :
        s?.phase === 'saved' ? 'SAVED ' + s.name.split('_').pop() : '';
    this.note.hidden = !short || (!running && this.busy);
    if (this.note.textContent !== short) this.note.textContent = short;
  }

  update(address, live, video) {
    if (!this.enabled) return;
    const target = hostPort(address || '');
    const rover = captureHosts.find(host => target === host + ':8000');
    const matches = Boolean(rover);
    // Keep STOP available during a disconnect, but refresh the token on a network change.
    if (rover && rover !== this.rover) {
      this.rover = rover;
      this.state = null;
      this.queued = '';
      this.error = '';
      this.next = 0;
    }
    this.root.hidden = !matches && !active(this.state);
    this.live = live && matches;
    this.busy = video?.requested || video?.status === 'saving';
    if (this.root.hidden) return;
    if (Date.now() >= this.next && !this.pending) this.request('status');
    if (matches && (active(this.state) || this.pending === 'start')) {
      for (const b of document.querySelectorAll('#new-run,#stop-log,[data-video-start],[data-video-stop]')) {
        b.disabled = true;
      }
    }
    this.render();
  }
}
