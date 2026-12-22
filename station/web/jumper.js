import { ScoutPlot } from './scout_plot.js';

// V22 hold-to-run controls. One physical press owns one request, even across Wi-Fi loss.
const number = (n, digits = 1) => Number.isFinite(n) ? n.toFixed(digits) : '--';

export class JumperPanels {
  constructor({ root, send, controls, source }) {
    this.source = source;
    this.send = send;
    this.controls = controls;
    this.id = 'scout_1';
    this.session = null;
    this.seq = 0;
    this.node = name => root.querySelector('#jumper-' + name);
    const canvas = this.node('plot');
    this.plot = canvas?.getContext ? new ScoutPlot(this.node) : null;
    this.actions = [...root.querySelectorAll('[data-op]')];
    this.node('connect').onclick = () => {
      const d = this.current().device;
      if (d) this.command(d.auto || d.connected || d.state === 'CONNECTING' ? 'DISCONNECT' : 'CONNECT');
    };
    this.node('stop').onclick = () => this.command('STOP');
    this.node('calibrate').onclick = () => this.command(this.calAction);
    for (const button of this.actions) {
      button.oncontextmenu = e => e.preventDefault();
      button.onpointerdown = e => {
        if (e.button !== 0 || !e.isPrimary || this.hold || button.disabled) return;
        button.setPointerCapture(e.pointerId);
        this.command(button.dataset.op, button);
      };
      button.onpointerup = button.onpointercancel = button.onlostpointercapture = () => {
        if (this.hold?.button === button) this.end();
      };
      button.onkeydown = e => {
        if (e.code === 'Enter' && !e.repeat && !this.hold) this.command(button.dataset.op, button);
      };
      button.onkeyup = e => {
        if (e.code === 'Enter' && this.hold?.button === button) this.end();
      };
      button.onblur = () => { if (this.hold?.button === button) this.end(); };
    }
    window.addEventListener('focus', () => this.render());
    window.addEventListener('blur', () => this.end());
    window.addEventListener('pagehide', () => this.end());
    document.addEventListener('visibilitychange', () => { if (document.hidden) this.end(); });
    setInterval(() => this.render(), 30);
    this.render();
  }

  current() {
    const { live, ageMs, telemetry, access } = this.source();
    const fleet = live && access?.api === 'v22' ? telemetry?.jumper : null;
    const device = fleet?.scouts?.[this.id];
    const age = device?.age_ms + fleet?.relay_age_ms + ageMs;
    const fresh = Boolean(device?.connected && device.board && age < fleet.max_age_ms);
    const operator = Boolean(device && this.controls && access?.operator);
    const stopped = telemetry?.cmd?.estop === true;
    const interactive = operator && fresh && !document.hidden && document.hasFocus()
      && document.body.dataset.cameraExpanded !== 'true';
    const driveReady = telemetry?.cmd?.estop === false && telemetry?.relayReady !== false && fleet?.allowed;
    const allowed = interactive && driveReady;
    return { fleet, device, fresh, age, operator, allowed, interactive, stopped, driveReady, access };
  }

  command(action, button) {
    const { operator, allowed, interactive, device, fleet, access } = this.current();
    if (!operator || (button && (!allowed || fleet.held))) return;
    if (action === 'CALIBRATE' || action === 'CANCEL_CAL') {
      if (!interactive || fleet.held || this.pending || this.hold || this.node('calibrate').disabled) return;
    }
    this.end();
    const msg = { type: 'jumper', api: 'v22', action, scout_id: this.id,
      request_id: ++this.seq, session: device.session, stamp: fleet.stamp };
    if (!this.send(msg)) return this.suspend('Request not sent');
    this.pending = { msg, at: performance.now(), client: access.client };
    this.notice = action + ' · waiting';
    if (button) this.hold = { msg, button, at: this.pending.at, started: this.pending.at, client: access.client };
    this.render();
  }

  end() {
    if (!this.hold) return;
    const { msg } = this.hold;
    this.hold = null;
    this.send({ ...msg, action: 'END' });
    this.notice = 'Released · check outputs';
  }

  suspend(notice) {
    this.end();
    this.pending = null;
    this.notice = notice;
  }

  onResult(result) {
    const p = this.pending;
    if (!p || result.client !== p.client || result.request_id !== p.msg.request_id ||
        result.scout_id !== this.id || result.session !== p.msg.session) return;
    if (result.status !== 'PENDING') {
      this.pending = null;
      if (result.status !== 'ACCEPTED') this.end();
    }
    this.notice = result.action + ' · ' + result.status;
  }

  render() {
    const { device: d, fleet, fresh, operator, allowed, interactive, stopped, driveReady, access } = this.current();
    const now = performance.now();
    if (d && d.session !== this.session) {
      this.session = d.session;
      this.suspend(this.pending && !['CONNECT', 'DISCONNECT'].includes(this.pending.msg.action)
        ? 'Unconfirmed · check outputs' : '');
    }
    if (this.hold) {
      const h = this.hold;
      if (!allowed || h.msg.session !== d.session || h.client !== access.client ||
          now - h.at > 100 || !this.send({ ...h.msg, action: 'KEEP', stamp: fleet.stamp })) {
        this.end();
      } else if (now - h.started > 200 && (!d.control_enabled || fleet.held !== this.id)) {
        this.end();
        this.notice = 'Control expired · release and press again';
      } else h.at = now;
    }
    if (this.pending && (this.pending.msg.session !== d?.session || now - this.pending.at > 1000)) {
      this.suspend('Unconfirmed · check outputs');
    }
    const board = fresh ? d.board : null, pose = fresh ? d.pose : null;
    const active = board && (board.wheel_on || board.load_on || board.servo_deg);
    const status = this.node('state');
    status.textContent = fresh ? (board.ready ? 'ONLINE' : 'CHECK') :
      d?.connected ? 'STALE' : d?.state || 'OFF';
    status.className = 'chip ' + (fresh && board.ready ? 'good' : d ? 'warn' : 'idle');
    this.node('battery').textContent = board ? number(board.battery_mv / 1000, 2) + ' V' : '--';
    const feedback = board ? [board.wheel_on && 'WHEEL', board.load_on && 'LOAD',
      board.servo_deg && board.servo_deg + '°'].filter(Boolean).join(' + ') || 'OFF' : 'UNKNOWN';
    this.node('device').textContent = board
      ? feedback + ' · ' + d.phase + ' · ' + number(d.rtt_ms, 0) + ' ms RTT'
      : d?.detail || (d ? 'Outputs unknown' : 'Waiting for Scout bridge');
    this.node('connect').disabled = !operator;
    this.node('connect').textContent = d?.auto || d?.connected || d?.state === 'CONNECTING'
      ? 'DISCONNECT' : 'CONNECT';
    this.node('stop').disabled = !operator || !d?.connected;
    const busy = active || fleet?.held || this.pending || this.hold;
    const onboard = board?.api === 'v22-exec/2';
    const remaining = pose?.calibration_remaining_s;
    const cancel = onboard && remaining != null;
    this.calAction = cancel ? 'CANCEL_CAL' : 'CALIBRATE';
    const calibrate = this.node('calibrate');
    calibrate.disabled = !interactive || !!busy || (!cancel && (!pose?.can_forward || remaining != null));
    calibrate.textContent = cancel ? 'CANCEL ' + number(remaining) + 's' : 'CALIBRATE';
    calibrate.title = cancel ? 'Cancel calibration' : !fresh ? 'Waiting for live Scout data' :
      !pose?.can_forward ? 'Keep the Scout still until the IMU is ready' :
      'Hold still for 3 s. Resets the origin and clears jump history.';
    // Keep the explanation and button state tied to the same fresh snapshot.
    const blocked = !this.controls || (access && !access.operator) ? 'Monitor only' :
      stopped ? 'E-STOP active · DRIVE → RELEASE E-STOP' :
      !fresh ? 'Waiting for live Scout data' :
      !driveReady ? 'Waiting for fresh drive status' :
      !interactive ? 'Focus Station to operate' :
      !board.ready ? 'Scout not ready · ' + board.reason :
      remaining != null ? 'Calibrating · hold still' :
      this.hold ? 'Release to stop' :
      fleet.held ? 'Another control is active' :
      active ? 'Waiting for outputs to stop' :
      this.pending ? 'Waiting for command response' : '';
    const hint = this.node('hint');
    hint.textContent = blocked || 'Ready · Hold one action. Release to stop.';
    hint.className = 'hint ' + (blocked ? 'locked' : 'ready');
    for (const button of this.actions) {
      const held = button === this.hold?.button;
      button.classList.toggle('on', held);
      button.disabled = !held && (!allowed || !!blocked);
      button.title = button.disabled ? blocked : 'Hold to operate. Release to stop.';
    }
    this.node('note').textContent = fresh ? this.notice || board.reason :
      d ? 'Outputs unknown · check link' : 'No current output feedback';
    this.plot?.update(fresh ? d : null);
    const flight = fresh ? d.flight : null;
    const landing = flight?.landing_xy_m;
    this.node('readings').textContent = [
      'Source    ' + (board ? (onboard ? 'ESP32' : 'Jetson') + ' · ' + board.api : '--'),
      'Board     ' + (board?.reason || '--'),
      'IMU       ' + (board ? (board.imu_ok && !board.imu_gap ? 'OK' : 'CHECK') : '--'),
      'Encoder   ' + (board ? (board.enc_ok ? 'OK' : 'CHECK') : '--'),
      'Wheel     ' + (board?.wheel_counts ?? '--') + ' counts',
      'Load      ' + (board?.load_total ?? '--') + ' counts',
      'Servo     ' + (board?.servo_deg ?? '--') + '°',
      'Pose      ' + (pose?.state || '--'),
      'Heading   ' + number(pose?.heading_deg) + '°',
      'Elevation ' + number(pose?.elevation_deg) + '°',
      'Travel    ' + number(fresh ? d.compression_mm : null) + ' mm',
      'Energy    ' + number(fresh ? d.stored_j : null, 2) + ' J',
      'Estimate  ' + (fresh ? d.prediction_status || flight?.mode || '--' : '--'),
      ...(flight ? [
        'Range     ' + number(flight.range_m, 2) + ' m',
        'Peak      ' + number(flight.height_m, 2) + ' m',
        'Duration  ' + number(flight.duration_s, 2) + ' s',
        'Land X/Y  ' + number(landing?.[0], 2) + ' / ' + number(landing?.[1], 2) + ' m'
      ] : []),
      ...(onboard ? [
        'Motion    ' + (d.motion || '--'),
        'History   ' + (d.history_count ?? '--'),
        'Boot ID   ' + (d.boot_id ?? '--')
      ] : []),
      'Link loss ' + (d?.losses ?? '--'),
      'Last fault ' + (d?.last_fault || '--'),
      'Late replies ' + (d?.late_replies ?? '--'),
      'Raw drops ' + (d?.dropped ?? '--')
    ].join('\n');
  }
}
