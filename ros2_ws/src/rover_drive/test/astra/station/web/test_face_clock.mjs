import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import vm from 'node:vm';

const source = readFileSync(new URL('./link.js', import.meta.url), 'utf8')
  .replace(/^import .*;$/m, '')
  .replaceAll('export ', '') + '\nthis.RoverLink = RoverLink;';

function fixture() {
  let now = 1000, socket;
  const packets = [];
  class Socket {
    static OPEN = 1;
    constructor() { this.readyState = 1; socket = this; }
    send(text) { packets.push(JSON.parse(text)); }
    close() { this.readyState = 3; }
  }
  const context = { WebSocket: Socket, performance: { now: () => now },
    STATION_LINK_WATCHDOG: { ping_interval_ms: 1000, pong_timeout_ms: 5000,
      connect_timeout_ms: 8000, max_pending_pings: 8 },
    setTimeout: () => 1, clearTimeout() {}, setInterval: () => 1, clearInterval() {} };
  vm.runInNewContext(source, context);
  const link = new context.RoverLink({ onHello() {}, onTelemetry() {}, onStatus() {} });
  link.connect('rover');
  socket.onopen();
  return { link, packets, socket, at: value => { now = value; } };
}

let checks = 0;
for (const rtt of [0, 50, 200]) {
  for (const delay of [0, 2070, 5000]) {
    for (const wallRewind of [false, true]) {
      const f = fixture();
      const ping = f.packets.at(-1);
      f.at(1000 + rtt);
      f.socket.onmessage({ data: JSON.stringify({ type: 'pong', id: ping.id,
        face_stamp_ns: String(10_000_000_000n + BigInt(rtt * 500_000)),
        face_clock_epoch: 'boot' }) });
      f.at(2000);
      // No Date/ROS time is available to the page's ordering clock.
      if (wallRewind) f.link.wallClock = -5_000;
      assert.equal(f.link.send({ type: 'flip', inverted: true }), true);
      const packet = f.packets.at(-1);
      assert.equal(packet.face_stamp_ns, '11000000000');
      assert.equal(packet.face_clock_epoch, 'boot');
      f.at(2000 + delay);
      assert.equal(packet.face_stamp_ns, '11000000000');
      checks++;
    }
  }
}
for (const rtt of [201, 2070, 5000]) {
  const f = fixture(), ping = f.packets.at(-1);
  f.at(1000 + rtt);
  f.socket.onmessage({ data: JSON.stringify({ type: 'pong', id: ping.id,
    face_stamp_ns: '10000000000', face_clock_epoch: 'boot' }) });
  assert.equal(f.link.send({ type: 'flip', inverted: true }), true);
  assert.equal(f.link.faceCorrection.state, 'PENDING');
  // An unavailable face clock does not gate ordinary drive input.
  assert.equal(f.link.send({ type: 'drive', forward: .2 }), true);
  checks++;
}
const f = fixture();
assert.equal(f.link.send({ type: 'flip', inverted: true }), true);
f.link._faceClock = { ns: 1n, at: 1000, epoch: 'old', rtt: 0 };
f.at(7000);
assert.equal(f.link.send({ type: 'flip', inverted: true }), true);
f.link._retireSocket();
assert.equal(f.link._faceClock, null);
console.log(`Station face clock: ${checks + 3} checks passed`);
