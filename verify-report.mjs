import { verifyMotion, verifyWorldMotion } from './src/telemetry.mjs';
import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { join } from 'node:path';
import { hash, steps, read, revision, verify } from './src/engine.mjs';
import { targets } from './src/targets.mjs';

const [dir, mode, original, targetPath] = process.argv.slice(2);
const summary = await read(join(dir, 'summary.json'));
const raw = await readFile(join(dir, 'case.json'));
const scenario = JSON.parse(raw),
  specs = steps(scenario);
assert.equal(summary.mode, mode);
assert.match(summary.runId, /^[0-9a-f-]{36}$/);
assert.equal(summary.passed, true);
assert.equal(summary.caseId, scenario.id);
assert.equal(summary.caseSha256, hash(raw));
if (original) assert.equal(hash(await readFile(original)), hash(raw));
if (targetPath) assert.deepEqual(summary.config, await read(targetPath));
if (revision) assert.equal(summary.sourceRevision, revision);
const slots = targets(mode, summary.runId, summary.config);
const ids = new Set(),
  results = summary.results;
assert.equal(results.length, slots.length);
assert.ok(
  Math.max(...results.map((r) => Date.parse(r.startedAt))) <
    Math.min(...results.map((r) => Date.parse(r.finishedAt))),
  'Slots must overlap',
);
for (const { slot, transport, namespace, rosDomainId } of slots) {
  const { details, ...row } = results[slot];
  assert.equal(row.slot, slot);
  assert.equal(details, transport + '-' + slot + '.json');
  assert.equal(row.namespace, namespace);
  assert.equal(row.transport, transport);
  assert.equal(row.rosDomainId, rosDomainId);
  const session = await read(join(dir, details));
  const { events, stderr, ...detail } = session;
  assert.deepEqual(detail, row);
  verify(session, specs, ids);
  const plugin = summary.config?.expectedPlugin;
  if (plugin) {
    assert.equal(events[0].payload.plugin, plugin);
    for (const step of row.results) {
      verifyMotion(step.request, step.actual, plugin);
      if (summary.config.simGroundTruth) verifyWorldMotion(step.request, step.actual);
    }
  }
  assert.deepEqual(row.request, row.results[0].request);
  assert.deepEqual(row.response, row.results[0].actual);
  assert.deepEqual(row.checks, row.results[0].checks);
}
console.log('Verified', slots.length, 'sessions and', ids.size, 'responses');
