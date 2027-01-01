#!/usr/bin/env node
/* The page's state machine, tested without a browser.
 *
 * The block between the two markers in static/index.html holds no DOM calls, so
 * this loads it verbatim and drives it. Two bugs shipped past review because
 * nothing tested this: a cursor pasted onto a path with no query string, and a
 * range button that asked for a new span while still carrying the old window's
 * cursor. Both are here now.
 *
 * Run with: node viewer/tests/page_state_test.js
 */
'use strict';

const fs = require('fs');
const path = require('path');

const SOURCE = fs.readFileSync(path.join(__dirname, '..', 'static', 'index.html'), 'utf8');
const OPEN = '/* ==== page state ====';
const CLOSE = '/* ==== end page state ==== */';

const start = SOURCE.indexOf(OPEN);
const end = SOURCE.indexOf(CLOSE);
if (start < 0 || end < 0 || end < start) {
  console.error('FAIL the page state markers are missing from static/index.html');
  process.exit(1);
}
const block = SOURCE.slice(start, end);

const api = new Function(`${block}
  return { urlFor, newWindow, windowRequest, foldWindow, setPath, satKey, satOrder,
           mergeSatRows, applySnapshot };`)();

let passed = 0;
const failures = [];

function check(name, condition, detail) {
  if (condition) {
    passed += 1;
  } else {
    failures.push(`${name}${detail ? `: ${detail}` : ''}`);
  }
}

function same(name, got, want) {
  check(name, JSON.stringify(got) === JSON.stringify(want), `got ${JSON.stringify(got)}`);
}

/* ---- urlFor ------------------------------------------------------------- */

same('urlFor with no params', api.urlFor('/api/snapshot', {}), '/api/snapshot');
same('urlFor skips null', api.urlFor('/api/snapshot', { since: null }), '/api/snapshot');
same('urlFor skips empty', api.urlFor('/api/clients', { top: 40, since: '' }),
     '/api/clients?top=40');
same('urlFor opens the query itself', api.urlFor('/api/snapshot', { since: 1.5 }),
     '/api/snapshot?since=1.5');

/* The bug. A path with no query string must not grow a bare ampersand. */
const snapshotUrl = api.urlFor('/api/snapshot', { since: 1798736248.0966632 });
check('no bare ampersand on a queryless path', !snapshotUrl.includes('&'), snapshotUrl);
check('cursor sits behind a question mark', snapshotUrl === '/api/snapshot?since=1798736248.0966632',
      snapshotUrl);

for (const [name, url] of Object.entries({
  snapshot: api.urlFor('/api/snapshot', { since: 1 }),
  history: api.urlFor('/api/history', { span: 3600, since: 2 }),
  long: api.urlFor('/api/long', { span: 300, boot: 7, since: 3 }),
  clients: api.urlFor('/api/clients', { top: 40, since: 4 }),
})) {
  const head = url.split('&')[0];
  check(`${name} url is well formed`, url.includes('&') === false || url.includes('?'), url);
  check(`${name} has no dangling separator`, !/[&?]$/.test(url), url);
  check(`${name} ampersands follow a question mark`, head.includes('?') || !url.includes('&'), url);
}

/* ---- windowRequest: the range buttons ----------------------------------- */

const held = api.newWindow(300, null);
held.points = [{ t: 100, off: 1 }, { t: 200, off: 2 }];
held.since = 200;

let request = api.windowRequest(held, 300, null, '/api/history');
same('steady state keeps the cursor', request.url, '/api/history?span=300&since=200');
check('steady state keeps the held points', request.state.points.length === 2);

/* The regression. A click on a new range must not carry the old cursor. */
request = api.windowRequest(held, 3600, null, '/api/history');
same('a new span drops the cursor', request.url, '/api/history?span=3600');
check('a new span starts an empty window', request.state.points.length === 0);
check('a new span does not mutate the held window', held.points.length === 2);

request = api.windowRequest(held, 300, 9, '/api/long');
same('a new boot drops the cursor', request.url, '/api/long?span=300&boot=9');
check('a new boot starts an empty window', request.state.points.length === 0);

request = api.windowRequest(null, 300, null, '/api/history');
same('no window at all asks for everything', request.url, '/api/history?span=300');

/* The whole point: after a range change, the next request must be whole. */
let state = api.newWindow(300, null);
state = api.foldWindow(state, { since: 0, samples: [{ t: 10 }, { t: 20 }] }, 'samples', 300, null);
check('a window fills up', state.since === 20, `since ${state.since}`);
state = api.foldWindow(api.windowRequest(state, 3600, null, '/api/history').state,
  { since: 0, samples: [{ t: 1 }, { t: 2 }, { t: 3 }] }, 'samples', 3600, null);
check('after a range change the new window holds only the new window',
      state.points.length === 3, JSON.stringify(state.points));
check('and it is not the old tail', !state.points.some((p) => p.t === 20));

/* ---- foldWindow --------------------------------------------------------- */

state = api.newWindow(300, null);
state = api.foldWindow(state, { since: 0, samples: [{ t: 10 }, { t: 20 }, { t: 30 }] },
  'samples', 300, null);
state = api.foldWindow(state, { since: 20, samples: [{ t: 20, off: 9 }, { t: 40 }] },
  'samples', 300, null);
same('the cursor point is refreshed, not duplicated', state.points.map((p) => p.t), [20, 30, 40]);
check('and it took the new value', state.points[0].off === 9);

state = api.foldWindow(state, { since: 35, samples: [] }, 'samples', 300, null);
same('points outside the window are dropped', state.points.map((p) => p.t), [40]);

state = api.newWindow(300, null);
state.points = [{ t: 5 }];
state = api.foldWindow(state, { since: 100, samples: [{ t: 101 }] }, 'samples', 300, null);
same('a gap heals from the floor', state.points.map((p) => p.t), [101]);

state = api.foldWindow(api.newWindow(300, null), { since: null, samples: [{ t: 1 }] },
  'samples', 300, null);
check('a payload with no floor keeps everything', state.points.length === 1);

/* ---- satellites --------------------------------------------------------- */

check('the same SV in two constellations is two satellites',
      api.satKey({ constellation: 'GPS', sv: 2 }) !== api.satKey({ constellation: 'GLONASS', sv: 2 }));

const rows = api.mergeSatRows(
  [{ constellation: 'GPS', sv: 1, cno: 40, prres_cm: 5 },
   { constellation: 'GLONASS', sv: 1, cno: 30, prres_cm: 6 }],
  { rows: [{ constellation: 'GPS', sv: 1, prres_cm: 9 }], removed: [] });
check('a partial row is laid over the row held', rows.find((r) => r.sv === 1
  && r.constellation === 'GPS').prres_cm === 9);
check('the other constellation is untouched',
      rows.find((r) => r.sv === 1 && r.constellation === 'GLONASS').cno === 30);

const gone = api.mergeSatRows(
  [{ constellation: 'GPS', sv: 1, cno: 40 }, { constellation: 'QZSS', sv: 3, cno: 20 }],
  { rows: [], removed: [{ constellation: 'QZSS', sv: 3, cno: 20 }] });
check('a satellite that left is gone', gone.length === 1 && gone[0].sv === 1);

const added = api.mergeSatRows([{ constellation: 'GPS', sv: 1, cno: 40 }],
  { rows: [{ constellation: 'Galileo', sv: 12, cno: 33, prres_cm: 2 }], removed: [] });
check('a satellite that arrived keeps its whole row',
      added.find((r) => r.constellation === 'Galileo').prres_cm === 2);

const unsorted = [{ constellation: 'GPS', sv: 4, cno: 10 },
                  { constellation: 'GLONASS', sv: 2, cno: 44 },
                  { constellation: 'Galileo', sv: 7, cno: 44 },
                  { constellation: 'QZSS', sv: 3, cno: 0 }];
same('the order matches the server, code point not locale',
     api.satOrder(unsorted.slice()).map((r) => `${r.constellation}/${r.sv}`),
     ['GLONASS/2', 'Galileo/7', 'GPS/4', 'QZSS/3']);

/* ---- setPath ------------------------------------------------------------ */

const tree = { receiver: { offset_ns: 1 }, sats: [{ sv: 1 }] };
check('a nested path is written', api.setPath(tree, 'receiver.offset_ns', 2)
  && tree.receiver.offset_ns === 2);
check('a missing branch is reported', api.setPath(tree, 'nope.offset_ns', 2) === false);
check('a path through a list is refused', api.setPath(tree, 'sats.sv', 2) === false);

/* ---- applySnapshot ------------------------------------------------------ */

/* The fold mutates the copy it is given, so every scenario builds its own. */
const fresh = () => ({
  polled_at: 10,
  receiver: { offset_ns: 1 },
  sats: [{ constellation: 'GPS', sv: 1, cno: 40 }],
});

let out = api.applySnapshot(null, null, fresh());
check('a whole payload becomes the copy', out.stamp === 10 && out.refetch === false);

out = api.applySnapshot(out.snap, out.stamp, {
  reset: false, polled_at: 12,
  changed: { 'receiver.offset_ns': 5,
             sats: { rows: [{ constellation: 'GPS', sv: 1, cno: 41 }], removed: [] } },
});
check('a delta moves one leaf', out.snap.receiver.offset_ns === 5);
check('and one satellite row', out.snap.sats[0].cno === 41);
check('and advances the stamp', out.stamp === 12);

const back = api.applySnapshot(fresh(), 20,
  { reset: false, polled_at: 11, changed: { 'receiver.offset_ns': 99 } });
check('a stamp that goes backwards replaces the copy',
  back.snap.polled_at === 11 && back.refetch === false);

const broken = api.applySnapshot(fresh(), 10,
  { reset: false, polled_at: 11, changed: { 'no.such.path': 1 } });
check('a delta the copy cannot take keeps the last good copy',
  broken.snap.receiver.offset_ns === 1);
check('and asks for a whole payload next time',
  broken.refetch === true && broken.stamp === null);

const reset = api.applySnapshot(fresh(), 10, { reset: true, polled_at: 11, changed: {} });
check('an explicit reset replaces the copy', reset.stamp === 11 && reset.refetch === false);

const onlySats = api.applySnapshot(fresh(), 10,
  { reset: false, polled_at: 11, changed: { sats: { rows: [], removed: [] } } });
check('a satellite-only delta leaves the scalars alone',
  onlySats.snap.receiver.offset_ns === 1 && onlySats.snap.sats.length === 1);

const noStamp = api.applySnapshot(fresh(), 10,
  { reset: false, changed: { 'receiver.offset_ns': 7 } });
check('a delta with no stamp in the envelope keeps the copy stamp',
  noStamp.stamp === 10 && noStamp.snap.receiver.offset_ns === 7);

/* ---- report ------------------------------------------------------------- */

for (const failure of failures) console.log(`FAIL ${failure}`);
console.log(`${passed} passed, ${failures.length} failed`);
process.exit(failures.length ? 1 : 0);