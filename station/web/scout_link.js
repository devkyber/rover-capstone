// The dashboard follows the selected rover. Older drive releases expose V22
// on a second socket. Neither drive nor video depends on its availability.
import { RoverLink, hostPort } from './link.js';

export class ScoutLink {
  constructor({ drive, state, reset, result, tunnelFor }) {
    this.drive = drive;
    this.state = state;
    this.reset = reset;
    this.result = result;
    this.tunnelFor = tunnelFor;
    this.relay = new RoverLink({
      onStatus: status => {
        if (status !== 'connected') {
          this.reset();
          this.access = this.sample = null;
        }
      },
      onHello: hello => { this.access = hello.scout; },
      onTelemetry: sample => {
        this.sample = sample;
        this.received = performance.now();
      },
      onJumperResult: result => this.onResult(this.relay, result)
    });
  }

  open(hello) {
    this.close();
    if (hello.scout?.api === 'v22') {
      this.channel = this.drive;
      this.access = hello.scout;
      return;
    }
    const address = hostPort(this.drive.address);
    // A lab SSH forward is opt-in and must never follow a change of rover.
    const local = this.tunnelFor && hostPort(this.tunnelFor) === address;
    this.channel = this.relay;
    this.relay.connect(local ? '127.0.0.1:18002' : address.replace(/:\d+$/, ':8002'));
  }

  close() {
    this.reset(); // end an active hold on the old channel before switching
    this.channel = this.access = this.sample = null;
    if (this.relay.address !== null) this.relay.disconnect();
  }

  source() {
    const { live, ageMs, telemetry } = this.state();
    const access = this.access;
    if (this.channel === this.drive) return { live, ageMs, telemetry, access };
    const elapsed = this.sample ? performance.now() - this.received : Infinity;
    const relayReady = this.sample?.cmd?.estop === false;
    return {
      live: live && this.relay.connected && elapsed < 500, ageMs: elapsed, access,
      telemetry: { jumper: this.sample?.jumper, cmd: telemetry?.cmd, relayReady }
    };
  }

  send(message) {
    return this.access?.api === 'v22' && this.channel?.send(message);
  }

  onResult(channel, result) {
    if (channel === this.channel) this.result(result);
  }
}
