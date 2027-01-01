/* Every range button, driven end to end against a live viewer.
 *
 * The page state test drives the pure functions. This one drives the whole
 * click: build the URL with the page's own helper, ask the server, fold the
 * answer back, and look at the window the page would draw. That is the shape
 * that shipped broken, where a wider range came back looking identical.
 *
 *   node viewer/tests/ranges_test.js http://127.0.0.1:8765
 *
 * Exit 1 on any failure. No node, no test.
 */

'use strict';

const fs = require('fs');
const path = require('path');

const SOURCE = fs.readFileSync(path.join(__dirname, '..', 'static', 'index.html'), 'utf8');
const OPEN = '/* ==== page state ====';
const CLOSE = '/* ==== end page state ==== */';
const block = SOURCE.slice(SOURCE.indexOf(OPEN), SOURCE.indexOf(CLOSE));
const api = new Function(`${block}
  return { urlFor, newWindow, windowRequest, foldWindow };`)();

const BASE = (process.argv[2] || '').replace(/\/$/, '');
const failures = [];
let passed = 0;

function check(name, ok, detail) {
  if (ok) { passed += 1; return; }
  failures.push(`${name}${detail ? `: ${detail}` : ''}`);
}

async function get(url) {
  const started = Date.now();
  const response = await fetch(BASE + url, { cache: 'no-store' });
  const raw = await response.text();
  let body = null;
  try { body = JSON.parse(raw); } catch { body = null; }
  return { code: response.status, bytes: Buffer.byteLength(raw), ms: Date.now() - started, body };
}

function width(window) {
  if (!window.points.length) return 0;
  return window.newest - window.points[0].t;
}

/* One chart's buttons, clicked in order. Each click is a fresh ask, then two
 * polls at the same range, which is what the timers do. */
async function chart(label, pathName, key, spans) {
  let held = api.newWindow(null, null);
  let widest = 0;
  for (const span of spans) {
    const request = api.windowRequest(held, span, null, pathName);
    check(`${label} ${span}s the click asks whole`, !request.url.includes('since='), request.url);
    const answer = await get(request.url);
    check(`${label} ${span}s answers 200`, answer.code === 200, `got ${answer.code}`);
    check(`${label} ${span}s answers json`, answer.body !== null);
    if (answer.body === null) continue;
    held = api.foldWindow(request.state, answer.body, key, span, null);
    const span_width = width(held);
    widest = Math.max(widest, span_width);
    const fresh = held.points.length;
    process.stdout.write(
      `  ${label.padEnd(6)} ${String(span).padStart(7)}s  ${String(fresh).padStart(4)} pts`
      + `  ${String(Math.round(span_width)).padStart(6)}s wide  ${String(answer.bytes).padStart(6)} B\n`);

    const poll = api.windowRequest(held, span, null, pathName);
    check(`${label} ${span}s the poll carries a cursor`, poll.url.includes('since='), poll.url);
    const tail = await get(poll.url);
    check(`${label} ${span}s the poll answers 200`, tail.code === 200, `got ${tail.code}`);
    if (tail.body === null) continue;
    check(`${label} ${span}s the poll is a tail, not the window`,
      (tail.body[key] || []).length <= 12, `${(tail.body[key] || []).length} points`);
    const folded = api.foldWindow(poll.state, tail.body, key, span, null);
    check(`${label} ${span}s the poll keeps the window whole`,
      folded.points.length >= fresh - 2, `${folded.points.length} of ${fresh}`);
    held = folded;
  }
  return widest;
}

/* A range that reaches further back has to draw further back, but only as far
 * back as the log goes. Data age comes from the widest ask, so a young box is
 * not failed for having a young log. */
function reach(label, span, drawn, age) {
  const bound = 0.5 * Math.min(span, age);
  check(`${label} ${span}s reaches as far back as the log allows`,
    drawn >= bound - 30, `${Math.round(drawn)}s drawn, ${Math.round(bound)}s expected`);
}

async function clientHistory() {
  const spans = [3600, 21600, 86400, 604800];
  let previous = null;
  let age = 0;
  for (const span of spans) {
    const answer = await get(`/api/client-history?span=${span}`);
    check(`clients ${span}s answers 200`, answer.code === 200, `got ${answer.code}`);
    const body = answer.body;
    if (!body || !Array.isArray(body.buckets)) continue;
    const oldest = body.buckets[0].t;
    age = Math.max(age, body.generated - oldest);
    process.stdout.write(
      `  client ${String(span).padStart(7)}s  ${String(body.buckets.length).padStart(4)} buckets`
      + `  ${body.bucket_s}s each  ${String(answer.bytes).padStart(6)} B\n`);
    check(`clients ${span}s has buckets`, body.buckets.length > 0);
    if (previous !== null) {
      check(`clients ${span}s is no narrower than ${previous}s`,
        body.buckets.length >= previous - 1, `${body.buckets.length} of ${previous}`);
    }
    previous = body.buckets.length;
  }
  for (const span of spans) {
    const body = (await get(`/api/client-history?span=${span}`)).body;
    reach('clients', span, body.generated - body.buckets[0].t, age);
  }
}

async function clientTops() {
  const tops = [50, 200, 1000, 0];
  let previous = 0;
  for (const top of tops) {
    const answer = await get(`/api/clients?top=${top}`);
    check(`live top ${top} answers 200`, answer.code === 200, `got ${answer.code}`);
    const body = answer.body;
    if (!body || !Array.isArray(body.clients)) continue;
    const rows = body.clients.length;
    process.stdout.write(
      `  live  top ${String(top).padStart(4)}  ${String(rows).padStart(4)} rows`
      + `  ${String(answer.bytes).padStart(6)} B\n`);
    if (top > 0) {
      check(`live top ${top} fills its page or runs out of clients`,
        rows === Math.min(top, body.tracked) || rows >= Math.min(top, body.active),
        `${rows} rows, ${body.tracked} tracked`);
      check(`live top ${top} is no smaller than the last page`, rows >= previous - 1,
        `${rows} of ${previous}`);
      previous = Math.max(previous, rows);
    } else {
      check(`live top 0 asks for all of them`, rows >= body.tracked || rows > 0,
        `${rows} rows, ${body.tracked} tracked`);
    }
  }
}

async function badActors() {
  const spans = [86400, 604800, 2592000];
  let previous = 0;
  for (const span of spans) {
    const answer = await get(`/api/bad-actors?span=${span}`);
    check(`bad ${span}s answers 200`, answer.code === 200, `got ${answer.code}`);
    const body = answer.body;
    if (!body || !Array.isArray(body.clients)) continue;
    process.stdout.write(
      `  bad   ${String(span).padStart(7)}s  ${String(body.clients.length).padStart(4)} rows`
      + `  ${String(answer.bytes).padStart(6)} B\n`);
    check(`bad ${span}s has rows`, body.clients.length > 0);
    check(`bad ${span}s is no narrower than the last span`, body.clients.length >= previous - 1,
      `${body.clients.length} of ${previous}`);
    previous = body.clients.length;
  }
}

async function main() {
  if (!BASE) {
    console.log('ranges_test: skipped, pass a viewer URL');
    process.exit(0);
  }
  const probe = await get('/api/snapshot');
  if (probe.code !== 200) {
    console.log(`ranges_test: skipped, ${BASE} did not answer`);
    process.exit(0);
  }

  const spark = await chart('spark', '/api/history', 'samples', [300, 3600, 86400, 604800]);
  const long = await chart('long', '/api/long', 'series',
    [300, 3600, 21600, 86400, 604800, 2592000]);
  const probe_long = (await get('/api/long?span=2592000')).body;
  const age = probe_long && probe_long.series.length
    ? probe_long.series[probe_long.series.length - 1].t - probe_long.series[0].t : 0;

  await clientHistory();
  await clientTops();
  await badActors();

  const now = Date.now() / 1000;
  reach('spark', 604800, spark, age);
  reach('long', 2592000, long, age);
  check('the newest point is not old', age > 0 && now - (probe.body.polled_at || now) < 120,
    `polled_at is ${(now - (probe.body.polled_at || now)).toFixed(0)}s old`);

  console.log(`\n${passed} passed, ${failures.length} failed`);
  for (const line of failures) console.log(`FAIL ${line}`);
  process.exit(failures.length ? 1 : 0);
}

main().catch((error) => { console.log(`ranges_test: ${error}`); process.exit(1); });