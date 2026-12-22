import assert from 'node:assert/strict';
import { FinalCapture, label } from './final_capture.js';

const buttons = [{}, {}, {}, {}], start = {}, stop = {}, output = {dataset:{}};
const root = {dataset:{}, querySelector: k => k === 'output' ? output : k.includes('start') ? start : stop};
globalThis.document = {getElementById: () => root, querySelectorAll: () => buttons};
globalThis.location = {hostname:'localhost', port:'8765'};
const calls = [];
globalThis.fetch = async (_, options) => {
  const {action, token} = JSON.parse(options.body);
  if (action === 'stop') assert.equal(token, 'session');
  calls.push(action);
  return {ok:true,json:async () => ({
    phase: {status:'idle', start:'starting', stop:'saving'}[action],
    token:'session', free_gb:55,
  })};
};
const ui = new FinalCapture(true);
ui.update('192.168.0.100', true, {});
assert.equal(root.hidden, true);
ui.update('192.168.0.200:8000', true, {});
await new Promise(resolve => setTimeout(resolve, 0));
assert.equal(start.disabled, false);
await Promise.all([start.onclick(), start.onclick()]);
ui.update('192.168.0.200', false, {});
assert.ok(buttons.every(b => b.disabled));
assert.equal(stop.disabled, false);
await stop.onclick();
assert.deepEqual(calls, ['status','start','stop']);
assert.equal(stop.disabled, true);
assert.ok(label({phase:'check',frames:[10,12],warnings:['Scout gap']}).includes('Scout gap'));
ui.state = {phase:'recording',seconds:4,video_ok:true,scout_ok:true,cpu_pct:97,load:'Load high'};
ui.render();
assert.ok(label(ui.state).includes('CPU 97%'));
assert.ok(output.textContent.includes('LOAD!'));
assert.equal(output.dataset.tone, 'warn');
ui.state = {phase:'check',frames:[100,100],name:'final_depth_04',load:'FINAL REC stopped: high CPU'};
ui.render();
assert.equal(output.textContent, 'REC STOP · LOAD');

// Both networks use the connected address, including the stop token.
const requests = [];
globalThis.fetch = async (_, options) => {
  const req = JSON.parse(options.body);
  requests.push(req);
  return {ok:true, json:async () => ({
    phase: {status:'idle', start:'recording', stop:'saving'}[req.action],
    token:req.rover, free_gb:66,
  })};
};
const poweron = new FinalCapture(true);
poweron.update('192.168.50.243:8001', true, {});
assert.ok(root.hidden);
assert.equal(requests.length, 0);
poweron.update('192.168.50.243', true, {});
await new Promise(resolve => setTimeout(resolve, 0));
assert.equal(root.hidden, false);
assert.equal(start.disabled, false);
await start.onclick();
poweron.update('192.168.50.243:8000', true, {});
await stop.onclick();
assert.deepEqual(requests.map(r => r.action), ['status','start','stop']);
assert.ok(requests.every(r => r.rover === '192.168.50.243'));
assert.equal(requests[2].token, '192.168.50.243');
poweron.update('192.168.0.200', true, {});
assert.equal(start.disabled, true);
assert.deepEqual(requests.at(-1), {action:'status', rover:'192.168.0.200'});
await new Promise(resolve => setTimeout(resolve, 0));
assert.equal(start.disabled, false);
poweron.next = 0;
poweron.update('192.168.0.200', true, {});
start.onclick();
poweron.update('192.168.50.243', true, {});
await new Promise(resolve => setTimeout(resolve, 0));
assert.equal(poweron.state, null);
assert.equal(requests.at(-1).action, 'status');
poweron.update('192.168.50.243', true, {});
await new Promise(resolve => setTimeout(resolve, 0));
assert.equal(poweron.state.token, '192.168.50.243');

