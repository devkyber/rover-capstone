import assert from 'node:assert/strict';
import { scoutView } from './scout_plot.js';

const path = Array.from({length:33}, (_,i) => [i/16, i/32, i*(32-i)/256]);
const data = {pose: {heading_deg: 25, elevation_deg: 12}, flight: {
  path_xyz_m: path, mode: 'preview', landing_xy_m: [2,1], range_m: Math.sqrt(5),
  height_m: 1, duration_s: 0.9, jump_id: 3}};
const view = scoutView(data);
assert.equal(view.mode, 'PREVIEW');
assert.equal(view.points.length, 33);
assert.deepEqual(view.points[16], [1,0.5,1]);
assert.match(view.label, /X 2.00 m   Y 1.00 m/);
assert.equal(view.az, 25);
data.flight.mode = 'jump';
assert.equal(scoutView(data,true).mode, 'JUMP #3');
assert.equal(scoutView(data,true).top, true);
assert.equal(scoutView(null).points.length, 0);
assert.equal(scoutView(null).az, undefined);
path[1][0] = Infinity;
assert.equal(scoutView(data).points.length,0);
path.pop();
assert.equal(scoutView(data).metrics.length,0);
assert.equal(scoutView({ prediction_status: 'No load reference.' }).label, 'No load reference.');
console.log('Scout plot: onboard preview, jump, missing and invalid frames passed');
