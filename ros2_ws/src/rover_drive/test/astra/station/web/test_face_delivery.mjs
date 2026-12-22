import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import vm from 'node:vm';

const code = readFileSync(new URL('./link.js', import.meta.url), 'utf8')
  .replace(/^import .*;$/m, '').replaceAll('export ', '') + '\nthis.Link = RoverLink;';
function fixture() {
  let now = 0, socket;
  const packets = [];
  class Socket {
    static OPEN = 1;
    constructor() { this.readyState = 1; socket = this; }
    send(s) { packets.push(JSON.parse(s)); }
    close() { this.readyState = 3; }
  }
  const context = { WebSocket: Socket, performance: { now: () => now },
    STATION_LINK_WATCHDOG: { ping_interval_ms: 1000, pong_timeout_ms: 5000,
      connect_timeout_ms: 8000, max_pending_pings: 8 },
    setInterval: () => 1, setTimeout: () => 1, clearTimeout() {}, clearInterval() {} };
  vm.runInNewContext(code, context);
  const link = new context.Link({ onHello() {}, onTelemetry() {}, onStatus() {} });
  const deliver = m => socket.onmessage({ data: JSON.stringify(m) });
  return { link, packets, deliver, at(t) { now = t; },
    open() { link._open(link._generation); socket.onopen(); },
    pong(t, epoch = 'boot') {
      const id = packets.filter(p => p.type === 'ping').at(-1).id;
      now = t;
      deliver({ type: 'pong', id, face_stamp_ns: String(10_000_000_000 + t * 500_000), face_clock_epoch: epoch });
    } };
}
const flips = f => f.packets.filter(p => p.type === 'flip');
const ui = readFileSync(new URL('./main.js', import.meta.url), 'utf8');
const render = ui.slice(ui.indexOf("  const inv = $('inverted');"), ui.indexOf("  const estop = $('estop');"));
function label(link) {
  const inv = { classList: { toggle() {} } };
  vm.runInNewContext(render, { $: () => inv, link, live: true, canControl: true, t: { inverted: false } });
  return inv.textContent;
}
let histories = 0;
for (const rtt of [0, 90, 200, 201, 250, 2070]) {
  for (const beforePong of [false, true]) {
    const f = fixture();
    f.link.connect('rover'); f.open();
    if (beforePong) { f.at(10); assert(f.link.send({ type: 'flip', inverted: true })); }
    f.pong(rtt);
    if (!beforePong) { f.at(rtt + 10); assert(f.link.send({ type: 'flip', inverted: true })); }
    assert.equal(f.link.faceCorrection.state, 'PENDING');
    assert.match(label(f.link), /OFF.*PENDING ON/);
    const packet = flips(f)[0];
    assert(packet && BigInt(packet.face_stamp_ns) <= 10_000_000_000n + BigInt((rtt + 110) * 1e6));
    // A matching face without the exact drive receipt is not an acknowledgement.
    f.deliver({ type: 'telemetry', inverted: true });
    f.link._ping();
    assert.equal(flips(f).length, 2);
    assert.deepEqual(flips(f)[1], packet);
    for (const ack of [{ ...packet, face_clock_epoch: 'other' }, { ...packet, face_stamp_ns: '1' },
      { ...packet, inverted: false }]) {
      f.deliver({ type: 'telemetry', manual_face_ack: ack });
      assert.equal(f.link.faceCorrection.state, 'PENDING');
    }
    // A transport reconnect preserves the original packet and retries it.
    f.link._retireSocket(); f.open(); f.pong(rtt + 20);
    assert.deepEqual(flips(f).at(-1), packet);
    f.deliver({ type: 'telemetry', manual_face_ack: packet });
    assert.equal(f.link.faceCorrection.state, 'ACKNOWLEDGED');
    assert.match(label(f.link), /ACKNOWLEDGED/);
    const count = flips(f).length;
    f.link._ping(); assert.equal(flips(f).length, count);
    histories++;
  }
}
for (const action of ['disconnect', 'address', 'epoch']) {
  const f = fixture(); f.link.connect('rover'); f.open(); f.pong(250);
  f.at(500); f.link.send({ type: 'flip', inverted: true });
  if (action === 'disconnect') f.link.disconnect();
  else if (action === 'address') f.link.connect('another-rover');
  else { f.link._retireSocket(); f.open(); f.pong(300, 'new-boot'); }
  assert.notEqual(f.link.faceCorrection.state, 'PENDING');
  assert.notEqual(f.link.faceCorrection.state, 'ACKNOWLEDGED');
}
const f = fixture(); f.link.connect('rover'); f.open();
f.link.send({ type: 'flip', inverted: true });
f.link.send({ type: 'flip', inverted: false });
assert(f.link.send({ type: 'drive', forward: .5 }));
f.pong(250);
assert.equal(flips(f).length, 1); assert.equal(flips(f)[0].inverted, false);
console.log(`Station delivery: ${histories} clock/retry/ack histories; reconnect, cancellation and latest intent PASS`);
