import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import vm from 'node:vm';

const source = readFileSync(new URL('./map.js', import.meta.url), 'utf8')
  .replace(/^import .*;$/m, '').replace('export class', 'class') + '\nthis.MapPanel = MapPanel;';
const elements = new Map();
function $(id) {
  if (!elements.has(id)) elements.set(id, {
    hidden: false, classList: { toggle() {} },
    addEventListener(type, fn) { this[type] = fn; }
  });
  return elements.get(id);
}
let now = 0, live = true;
const context = { $, performance: { now: () => now } };
vm.runInNewContext(source, context);
const sent = [];
const panel = new context.MapPanel({
  canControl: true, isLive: () => live,
  send: m => { sent.push(m.action); return true; }
});
const explore = $('m-explore'), detail = $('mission-detail');
panel.onTelemetry({ mission: { state: 'IDLE', nav_ready: true } });
explore.click();
assert.equal(explore.disabled, true);
explore.click();
assert.deepEqual(sent, ['explore']);
now += 1000;
panel.refreshControls();
assert.equal(explore.disabled, false);
panel.onTelemetry({ mission: { state: 'EXPLORE', detail: 'waiting for D455 floor',
  pilot_reason: 'turn blocked', nav_ready: false, drive_ready: false, scan_age_s: .6, depth_movers: 2 } });
panel.onTelemetry({ pose: [0, 0, 0] });
for (const text of ['waiting for D455 floor', 'turn blocked', 'Drive unavailable',
                    'Nav waiting · Check scan and odometry', 'Scan age 0.60 s', 'Depth tracks 2']) {
  assert.ok(detail.textContent.includes(text));
}
assert.equal(explore.disabled, true);
explore.click();
for (const id of ['m-pause', 'm-cancel']) {
  assert.equal($(id).disabled, false);
  $(id).click();
}
assert.deepEqual(sent, ['explore', 'pause', 'cancel']);
panel.onTelemetry({ mission: { state: 'FAILED', detail: 'no route', pilot_reason: 'failed',
  nav_ready: true, drive_ready: false, estop: true } });
assert.equal(detail.textContent, 'E-STOP · no route · Drive unavailable · Nav ready');
assert.equal(explore.disabled, false);
live = false;
panel.refreshControls();
assert.equal(explore.disabled, true);
assert.equal(detail.textContent, 'Waiting for live rover telemetry');
