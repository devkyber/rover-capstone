import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import vm from 'node:vm';

const source = readFileSync(new URL('./main.js', import.meta.url), 'utf8');
const controls = {};
let posts = 0;
const $ = id => controls[id] ??= { showModal() {}, close() {}, addEventListener(k, fn) { this[k] = fn; } };
const page = {
  $, location: { hostname: '127.0.0.1' }, canControl: true, logEvent() {},
  latest: { cmd: { estop: false } }, fresh: () => true, link: { connected: true, address: 'rover.local' },
  fetch: async (path, args) => {
    posts++;
    assert.equal(path, '/api/service/restart');
    assert.deepEqual(JSON.parse(args.body), { rover: 'rover.local', parked: true });
    return { json: async () => ({ result: 'ok' }) };
  },
};
vm.runInNewContext(source.slice(source.indexOf('const restartButton'), source.indexOf("$('connect').addEventListener")), page);
$('restart-service').click();
assert.equal($('restart-confirm').hidden, true);
page.latest.cmd.estop = true;
$('restart-service').click();
assert.equal($('restart-confirm').hidden, false);
page.link.connected = false;
await $('restart-confirm').click();
assert.equal(posts, 0);
page.link.connected = true;
$('restart-service').click();
await Promise.all([$('restart-confirm').click(), $('restart-confirm').click()]);
assert.equal(posts, 1);
assert.match($('restart-status').textContent, /IDLE/);
