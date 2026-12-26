// Run with Node.js 24 from the root of robot_auto_test. Only temporary copies are modified.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { mkdtempSync, readFileSync, writeFileSync, cpSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';

const read = (p) => JSON.parse(readFileSync(p, 'utf8'));
const write = (p, x) => writeFileSync(p, JSON.stringify(x));
function run(dir, ...args) {
  const p = spawnSync(process.execPath, args, {
    encoding: 'utf8',
    timeout: 30000,
    env: { ...process.env, RESULTS_DIR: dir },
  });
  if (p.error) throw p.error;
  assert.ok(Number.isInteger(p.status), p.signal);
  return p;
}
function success(p) {
  assert.equal(p.status, 0, p.stderr || p.stdout);
  return p.stdout.trim();
}
function temp(t) {
  const path = mkdtempSync(join(tmpdir(), 'robot-review-'));
  t.after(() => rmSync(path, { recursive: true, force: true }));
  return path;
}
test('baseline and corrupted evidence', async (t) => {
  const root = temp(t);
  const fleet = join(root, 'fleet');
  for (const id of ['mobile-ros', 'station-mqtt'])
    success(run(fleet, 'fleet.mjs', 'group', id, 'demo'));
  const merge = (d) => run(d, 'fleet.mjs', 'merge', d, 'demo');
  success(merge(fleet));
  const single = success(run(root, 'run.mjs', 'demo'));
  const verify = (d) => run(d, 'verify-report.mjs', d, 'demo');
  success(verify(single));
  await t.test('runner rejects unexpected route', (t) => {
    const c = read('case.json');
    c.request.route = 'unknown-route';
    const path = join(root, 'negative.json');
    write(path, c);
    const p = run(root, 'run.mjs', 'demo', path);
    assert.equal(p.status, 1);
    const result = read(join(p.stdout.trim(), 'summary.json'));
    assert.equal(result.passed, false);
    assert.ok(result.results.every((r) => r.response.status === 'rejected'));
  });
  for (const [name, change] of [
    ['wrong actual status', (r) => (r.results[0].actual.status = 'rejected')],
    ['missing events', (r) => (r.events = [])],
    ['failed worker', (r) => (r.exit.code = 1)],
    ['missing result (control)', (r) => r.results.pop()],
  ])
    await t.test('merge rejects ' + name, (t) => {
      const d = temp(t);
      cpSync(fleet, d, { recursive: true });
      const path = join(d, 'mobile-ros.json');
      const r = read(path);
      change(r);
      write(path, r);
      assert.notEqual(merge(d).status, 0, 'merge accepted ' + name);
    });
  await t.test('verify rejects response contradicting expectation', (t) => {
    const d = temp(t);
    cpSync(single, d, { recursive: true });
    const s = read(join(d, 'summary.json'));
    const r = s.results[0];
    const detail = read(join(d, r.details));
    for (const x of [r, detail]) {
      x.response.status = 'rejected';
      x.checks.find((c) => c.field === 'status').actual = 'rejected';
    }
    detail.events.find((e) => e.type === 'received').payload.status = 'rejected';
    write(join(d, r.details), detail);
    write(join(d, 'summary.json'), s);
    assert.notEqual(verify(d).status, 0, 'verify accepted rejected response');
  });
});
