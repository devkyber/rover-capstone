import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';

const source = readFileSync(new URL('./battery.js', import.meta.url), 'utf8');
const { batteryNotice } = await import('data:text/javascript,' + encodeURIComponent(source));
const limits = { low_v: 21 };
const critical = { level: 'stop' };
const last = { v: 17.32 };
const warning = batteryNotice(critical, last, limits);
assert.equal(warning.tone, 'bad');
assert.match(warning.text, /Stop driving/);
assert.doesNotMatch(warning.text, /teleop/);
const stale = batteryNotice(critical, last, limits, false);
assert.equal(stale.tone, 'bad');
assert.match(stale.text, /Last report before link loss.*17.32 V/);
assert.match(batteryNotice(critical, null, limits, false).text, /CRITICAL/);
assert.equal(batteryNotice(null, last, limits, false).text, '');
assert.match(batteryNotice(null, { v: 20 }, limits).text, /LOW BATTERY/);
assert.equal(batteryNotice(null, { v: 23 }, limits).text, '');
