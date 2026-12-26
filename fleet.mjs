import assert from 'node:assert/strict';
import { randomUUID } from 'node:crypto';
import { mkdir, readdir, readFile } from 'node:fs/promises';
import { hostname } from 'node:os';
import { join } from 'node:path';
import { execute, verify, hash, steps, read, save, revision } from './src/engine.mjs';
import { publish } from './src/report.mjs';

const raw = await readFile(new URL('./assets/catalog.json', import.meta.url));
const catalog = JSON.parse(raw),
  catalogSha256 = hash(raw);
const planName = process.env.FLEET_PLAN ?? 'release';
const plan = catalog.plans[planName];
assert.ok(
  Array.isArray(plan) && plan.length && new Set(plan.map((g) => g.id)).size === plan.length,
);
const [command, arg, mode = 'transport'] = process.argv.slice(2);
assert.ok(['transport', 'demo'].includes(mode));
const groups = await Promise.all(
  plan.map(async (group) => {
    assert.match(group.id, /^[a-z0-9-]+$/);
    assert.ok(['ros2', 'mqtt'].includes(group.environment));
    const profile = group.vehicle + '@' + group.version;
    const path = catalog.packs[profile];
    assert.match(path, /^packs\/[a-z0-9.-]+\.json$/);
    const bytes = await readFile(new URL('./assets/' + path, import.meta.url));
    const pack = { ...JSON.parse(bytes), path, sha256: hash(bytes) };
    assert.equal(pack.vehicle + '@' + pack.version, profile);
    assert.ok(typeof pack.route === 'string' && pack.route);
    const specs = steps({
      id: group.id,
      timeoutMs: 15000,
      steps: group.cases.map((id) => {
        const { route, status } = catalog.cases[id];
        assert.ok(typeof route === 'string' && typeof status === 'string');
        return {
          id,
          request: { command: 'start', route: route === 'pack' ? pack.route : route },
          expected: { command: 'start', status },
        };
      }),
    });
    return { group, profile, pack, specs };
  }),
);
const file = (g) => g.id + '.json';
if (command === 'plan') {
  console.log(JSON.stringify({ include: plan.map(({ id }) => ({ group: id })) }));
} else if (command === 'group') {
  const selected = groups.find((x) => x.group.id === arg);
  assert.ok(selected, 'Unknown group');
  const { group, profile, pack, specs } = selected;
  const sessionId = 'group_' + randomUUID().replaceAll('-', '');
  const session = await execute(
    {
      mode,
      profile,
      namespace: sessionId,
      transport: group.environment,
      rosDomainId: group.environment === 'ros2' ? 41 : null,
    },
    specs,
  );
  const dir = process.env.RESULTS_DIR || 'fleet-results';
  await mkdir(dir, { recursive: true });
  await save(join(dir, file(group)), {
    group,
    pack,
    sessionId,
    mode,
    planName,
    catalogSha256,
    revision,
    job: process.env.FLEET_JOB || null,
    runner: process.env.FLEET_RUNNER || hostname(),
    ...session,
  });
  if (!session.passed) process.exitCode = 1;
} else if (command === 'merge') {
  await mkdir(arg, { recursive: true });
  const files = (await readdir(arg)).filter((f) => f.endsWith('.json') && f !== 'summary.json');
  const ids = new Set(),
    sessions = new Set(),
    rows = [],
    valid = [];
  for (const { group, pack, specs } of groups) {
    const name = group.id;
    let report;
    try {
      report = await read(join(arg, file(group)));
      assert.deepEqual(report.group, group);
      assert.deepEqual(report.pack, pack);
      assert.equal(report.transport, group.environment);
      assert.equal(report.rosDomainId, group.environment === 'ros2' ? 41 : null);
      assert.match(report.sessionId, /^group_[0-9a-f]{32}$/);
      assert.equal(report.namespace, report.sessionId);
      assert.ok(!sessions.has(report.sessionId));
      sessions.add(report.sessionId);
      for (const [k, v] of Object.entries({ mode, planName, catalogSha256, revision }))
        assert.equal(report[k], v);
      if (mode === 'transport') {
        const prefix = process.env.FLEET_JOB_PREFIX;
        assert.ok(prefix, 'Missing FLEET_JOB_PREFIX');
        assert.equal(report.job, prefix + ':' + name);
      }
      verify(report, specs, ids);
      valid.push(report);
      rows.push({ ...report, name });
    } catch (error) {
      rows.push({ name, status: 'ERROR', reason: error.message, report });
    }
  }
  for (const f of files)
    if (!plan.some((g) => file(g) === f))
      rows.push({ name: f, status: 'ERROR', reason: 'Unexpected file' });
  const passed = rows.every((r) => r.status === 'PASS');
  const summary = {
    mode,
    revision,
    planName,
    catalogSha256,
    passed,
    groups: plan.length,
    matrixJobs: new Set(valid.map((r) => r.job).filter(Boolean)).size,
    reportedHostnames: new Set(valid.map((r) => r.runner)).size,
    environmentStarts: valid.length,
    passedCases: valid.reduce((n, r) => n + r.results.length, 0),
    errors: rows.filter((r) => r.status !== 'PASS').map(({ name, reason }) => ({ name, reason })),
  };
  await save(join(arg, 'summary.json'), summary);
  await publish(arg, rows);
  console.log(JSON.stringify(summary));
  if (!passed) process.exitCode = 1;
} else throw Error('Use plan, group GROUP [mode], or merge DIR [mode]');
