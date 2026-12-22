import assert from 'node:assert/strict';
import { matched, summary } from './side_trial.js';

const ref = {mode:'B',valid:'1',goal_x:'2',goal_y:'1',goal_yaw:'',start_x:'0',
  start_y:'0',start_yaw:'0',success:'1',stalled_s:'2',arrival_s:'11',distance_m:'2.5',repeats:'2'};
const fail = {...ref,mode:'A',success:'0',arrival_s:'',stalled_s:'4'};
const pass = {...ref,mode:'A',start_yaw:String(2*Math.PI-.05)};
const invalid = [{start_yaw:'.3'}, {start_x:'.21'}, {goal_x:'2.1'}, {goal_yaw:'0'}]
  .map(r=>({...ref,...r}));
const valid = matched([...invalid,pass,fail,ref,{...ref,valid:'0',goal_x:'5'}]);
assert.deepEqual(valid,[pass,fail,ref]);
assert.deepEqual(summary(valid,'A'), ['A','50% (1/2)','3.0','11.0','2.5','2.0']);
assert.equal(summary([fail],'A')[3],'–');
assert.equal(summary([],'B')[1],'–');
