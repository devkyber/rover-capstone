import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { ScoutLink } from './scout_link.js';
import { JumperPanels } from './jumper.js';

const html = readFileSync(new URL('./index.html', import.meta.url), 'utf8');
const quick = html.split('class="jumper-ownership">')[1].split('</div>')[0];
assert.equal(html.match(/id="jumper-calibrate"/g)?.length, 1);
assert.match(quick, /jumper-connect.*jumper-calibrate.*jumper-stop/s);

// Two real link implementations, simulated sockets and a minimal panel DOM.
const sockets = [];
globalThis.WebSocket = class {
  static OPEN = 1;
  constructor(url) { this.url = url; this.sent = []; sockets.push(this); }
  open() { this.readyState = 1; this.onopen(); }
  close() { this.readyState = 3; }
  send(text) { this.sent.push(JSON.parse(text)); }
  receive(m) { this.onmessage({ data: JSON.stringify(m) }); }
};
globalThis.window = { addEventListener() {} };
globalThis.document = { ...window, hasFocus: () => true, body: { dataset: {} } };
const wheel = { dataset: { op: 'WHEEL' }, classList: { toggle() {} } };
const nodes = {};
const root = { querySelector: name => nodes[name] ??= {},
  querySelectorAll: name => name === '[data-op]' ? [wheel] : [] };
const drive = { address: 'rover.local', sent: [], send(m) { this.sent.push(m); return true; } };
const state = { live: true, ageMs: 1, telemetry: { cmd: { estop: false } } };
const scout = new ScoutLink({ drive, state: () => state, reset: () => panel.suspend(''),
  result: result => panel.onResult(result), tunnelFor: 'lab.local' });
const interval = globalThis.setInterval;
globalThis.setInterval = () => {};
const panel = new JumperPanels({ root, controls: true, source: () => scout.source(),
  send: msg => scout.send(msg) });
globalThis.setInterval = interval;
const access = { api: 'v22', client: 'operator', operator: true };
const device = { session: 'A', connected: true, age_ms: 1, board: { ready: true } };
const jumper = { scouts: { scout_1: device }, relay_age_ms: 1, max_age_ms: 160, allowed: true };
function ready(socket) {
  socket.open();
  socket.receive({ type: 'hello', scout: access });
  socket.receive({ type: 'telemetry', cmd: { estop: false }, jumper });
  panel.render();
  assert.equal(wheel.disabled, false);
}
try {
  scout.open({});
  const first = sockets[0];
  assert.equal(first.url, 'ws://rover.local:8002/control');
  ready(first);
  wheel.onkeydown({ code: 'Enter' });
  assert.deepEqual(first.sent.filter(m => m.action).map(m => m.action), ['WHEEL', 'KEEP']);
  assert.equal(drive.sent.length, 0);
  first.onclose();
  assert.equal(panel.hold, null);
  assert.equal(scout.source().live, false);
  // Advance the retry immediately, then inject a late frame from the lost socket.
  scout.relay.connect(scout.relay.address);
  const second = sockets[1];
  ready(second);
  first.receive({ type: 'hello', scout: { ...access, operator: false } });
  panel.render();
  assert.equal(wheel.disabled, false);
  assert.equal(second.sent.some(m => m.action), false);
  state.telemetry.cmd.estop = true;
  panel.render();
  assert.equal(wheel.disabled, true);
  assert.match(nodes['#jumper-hint'].textContent, /E-STOP active.*DRIVE.*RELEASE E-STOP/);
  assert.equal(wheel.title, nodes['#jumper-hint'].textContent);
  scout.received -= 600;
  panel.render();
  assert.match(wheel.title, /E-STOP active/);
  assert.equal(wheel.disabled, true);
  state.telemetry.cmd.estop = false;
  second.receive({ type: 'telemetry', cmd: { estop: true }, jumper });
  panel.render();
  assert.equal(wheel.disabled, true);
  second.receive({ type: 'telemetry', cmd: { estop: false }, jumper });
  panel.render();
  assert.equal(wheel.disabled, false);
  assert.match(nodes['#jumper-hint'].textContent, /Ready/);
  for (const patch of [{board:{ready:false,reason:'UNSTABLE'}}, {age_ms:170},
                       {pose:{calibration_remaining_s:2}}, {board:{ready:true,wheel_on:true}}]) {
    const blocked = {...jumper,scouts:{scout_1:{...device,...patch}}};
    second.receive({ type:'telemetry',cmd:{estop:false},jumper:blocked });
    panel.render();
    assert.equal(wheel.disabled,true);
    assert.ok(wheel.title);
    second.receive({ type:'telemetry',cmd:{estop:false},jumper });
    panel.render();
    assert.equal(wheel.disabled,false);
  }
  assert.equal(second.sent.some(m => m.action), false);
  scout.received -= 600;
  panel.render();
  assert.equal(wheel.disabled, true);
  second.receive({ type: 'telemetry', cmd: { estop: false }, jumper });
  panel.render();
  wheel.onkeydown({ code: 'Enter' });
  scout.close();
  assert.equal(second.sent.at(-1).action, 'END');
  assert.equal(second.readyState, 3);
  assert.equal(scout.relay.address, null);
  drive.address = 'lab.local';
  scout.open({});
  assert.equal(sockets.at(-1).url, 'ws://127.0.0.1:18002/control');
  drive.address = 'field.local:8000';
  scout.open({});
  assert.equal(sockets.at(-1).url, 'ws://field.local:8002/control');
  const count = sockets.length;
  scout.open({ scout: access });
  state.telemetry.jumper = jumper;
  panel.render();
  assert.equal(sockets.length, count);
  assert.equal(wheel.disabled, false);
  wheel.onkeydown({ code: 'Enter' });
  state.live = false;
  panel.render();
  assert.deepEqual(drive.sent.map(m => m.action), ['WHEEL', 'KEEP', 'END']);
  state.live = true;
  Object.assign(device, { board: { ready: true, api: 'v22-exec/2' },
    pose: { calibration_remaining_s: 1.5 }, history_count: 2,
    flight: { range_m: 1.25, height_m: 0.4, landing_xy_m: [1.25, 0] } });
  panel.render();
  state.telemetry.cmd.estop = true;
  jumper.allowed = false;
  panel.render();
  const readings = nodes['#jumper-readings'];
  const cal = nodes['#jumper-calibrate'];
  assert.match(readings.textContent, /ESP32 · v22-exec\/2/);
  assert.match(readings.textContent, /1.25 m/);
  assert.equal(wheel.disabled, true);
  assert.equal(cal.disabled, false);
  wheel.onkeydown({ code: 'Enter' });
  assert.equal(drive.sent.at(-1).action, 'END');
  assert.match(cal.textContent, /^CANCEL /);
  cal.onclick();
  assert.equal(drive.sent.at(-1).action, 'CANCEL_CAL');
  device.age_ms = 170;
  panel.render();
  assert.doesNotMatch(readings.textContent, /1.25 m|ESP32/);
  assert.equal(cal.disabled, true);
  cal.onclick();
  assert.equal(drive.sent.length, 4);
  panel.suspend('');
  device.age_ms = 1;
  device.pose = { can_forward: true };
  panel.render();
  assert.equal(cal.disabled, false);
  cal.onclick();
  assert.equal(drive.sent.at(-1).action, 'CALIBRATE');
  assert.ok(drive.sent.every(m => m.scout_id === 'scout_1'));
  assert.equal(wheel.disabled, true);
  console.log('V22 dashboard routing, hold expiry, reconnect and E-STOP passed');
} finally {
  scout.close();
}
