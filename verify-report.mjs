import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import { readFile } from 'node:fs/promises';
import { join } from 'node:path';

const [directory, mode] = process.argv.slice(2);
assert.ok(directory && ['demo', 'transport'].includes(mode),
  'Usage: node verify-report.mjs RESULTS_DIRECTORY demo|transport');
const load = async name => JSON.parse(await readFile(join(directory, name), 'utf8'));
const summary = await load('summary.json');
const caseBytes = await readFile(join(directory, 'case.json'));
const scenario = JSON.parse(caseBytes);
assert.equal(summary.mode, mode);
assert.match(summary.runId, /^[0-9a-f-]{36}$/);
assert.equal(summary.passed, true);
assert.equal(summary.caseId, scenario.id);
assert.equal(summary.caseSha256, createHash('sha256').update(caseBytes).digest('hex'));
if (process.env.SOURCE_REVISION) assert.equal(summary.sourceRevision, process.env.SOURCE_REVISION);

const results = summary.results;
assert.deepEqual(results.map(result => result.transport).sort(), ['mqtt', 'mqtt', 'ros2', 'ros2']);
assert.equal(new Set(results.map(result => result.namespace)).size, 4);
assert.equal(new Set(results.map(result => result.request.requestId)).size, 4);
assert.equal(new Set(results.filter(result => result.transport === 'ros2')
  .map(result => result.rosDomainId)).size, 2);
assert.ok(Math.max(...results.map(result => Date.parse(result.startedAt))) <
  Math.min(...results.map(result => Date.parse(result.finishedAt))), 'All slots must overlap');

for (const result of results) {
  assert.equal(result.namespace, 'run_' + summary.runId.replaceAll('-', '') + '_' + result.slot);
  const { events, stderr, ...detail } = await load(result.details);
  const { details, ...expected } = result;
  assert.deepEqual(detail, expected);
  assert.ok(detail.passed);
  assert.ok(detail.checks.every(check => check.passed));
  assert.deepEqual(Object.fromEntries(detail.checks.map(check => [check.field, check.expected])),
    { ...scenario.expected, requestId: detail.request.requestId });
  assert.deepEqual(events.filter(event => event.type === 'sent').map(event => event.payload),
    [detail.request]);
  assert.deepEqual(events.filter(event => event.type === 'received').map(event => event.payload),
    [detail.response]);
  assert.equal(detail.response.requestId, detail.request.requestId);
}
console.log(`Verified four overlapping ${mode} slots and their report evidence.`);
