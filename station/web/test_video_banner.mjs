import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import vm from 'node:vm';

const source = readFileSync(new URL('./main.js', import.meta.url), 'utf8');
const banner = { classList: { toggle() {} } };
const message = {};
const video = { supported: true, address: 'lab', lastFrameAt: 0 };
let now = 100;
const page = {
  rover: { camera: false }, link: { address: 'lab' }, videoMemory: {}, video,
  performance: { now: () => now }, setText() {},
  $: id => id === 'video-banner' ? banner : message,
};
vm.runInNewContext(source.match(/function updateVideoBanner\([\s\S]*?\n\}/)[0], page);
function refresh(camera, stop = false) {
  page.updateVideoBanner({ camera }, true, true, stop);
  return message.textContent;
}
assert.match(refresh(null), /camera is off/);
assert.match(refresh({ fps: 8 }), /Waiting/);
video.lastFrameAt = now;
assert.equal(refresh({ fps: 8 }), '');
assert.equal(banner.hidden, true);
assert.equal(refresh(null), '');
assert.equal(refresh({ fps: 8 }, true), 'E-STOP');
now += 2500;
assert.match(refresh({ fps: 8 }), /stalled/);
page.rover.camera = true;
assert.match(refresh(null), /camera is off/);
video.lastFrameAt = now;
assert.equal(refresh({ fps: 8 }), '');
page.link.address = 'other';
assert.match(refresh(null), /camera is off/);
