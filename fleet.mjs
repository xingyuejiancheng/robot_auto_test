import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { createHash, randomUUID } from 'node:crypto';
import { mkdir, readdir, readFile, writeFile } from 'node:fs/promises';
import { hostname } from 'node:os';
import { join } from 'node:path';
import { createInterface } from 'node:readline';

const raw = await readFile(new URL('./assets/catalog.json', import.meta.url));
const catalog = JSON.parse(raw);
const digest = createHash('sha256').update(raw).digest('hex');
const packs = new Map(await Promise.all(Object.entries(catalog.packs).map(async ([key, path]) => {
  const bytes = await readFile(new URL('./assets/' + path, import.meta.url));
  const pack = JSON.parse(bytes);
  assert.equal(pack.vehicle + '@' + pack.version, key);
  return [key, {...pack, path, sha256:createHash('sha256').update(bytes).digest('hex')}];
})));
const revision = process.env.SOURCE_REVISION || null;
const plan = catalog.plans.release;
const [command, argument, mode = 'transport'] = process.argv.slice(2);

if (command === 'plan') {
  console.log(JSON.stringify({ include: plan.map(({id}) => ({group: id})) }));
} else if (command === 'group') {
  assert.ok(['transport', 'demo'].includes(mode));
  const group = plan.find(({id}) => id === argument);
  assert.ok(group, 'Unknown group');
  await runGroup(group);
} else if (command === 'merge') {
  await merge(argument);
} else {
  throw new Error('Use plan, group GROUP [demo|transport], or merge REPORT_DIRECTORY');
}

function selectedPack(group) {
  const pack = packs.get(group.vehicle + '@' + group.version);
  assert.ok(pack, 'Missing versioned pack');
  return pack;
}

function cases(group) {
  const pack = selectedPack(group);
  return group.cases.map(id => {
    const spec = catalog.cases[id];
    return { id, route: spec.route === 'pack' ? pack.route : spec.route, expected: spec.status };
  });
}

async function runGroup(group) {
  const sessionId = 'group_' + randomUUID().replaceAll('-', '');
  const expected = cases(group);
  const commands = expected.map(({route}) => ({command:'start', route, requestId:randomUUID()}));
  const startedAt = new Date().toISOString();
  const events = [];
  let stderr = '';
  const args = mode === 'demo' ? ['fleet-fixture.mjs'] : ['transport.py', group.environment, sessionId];
  const worker = spawn(mode === 'demo' ? process.execPath : 'python3', args, {
    env: {...process.env, ROS_DOMAIN_ID:'41'}, stdio:['pipe','pipe','pipe'],
  });
  worker.stdin.on('error', error => { stderr += error.message + '\n'; });
  worker.stderr.on('data', chunk => { stderr = (stderr + chunk.toString()).slice(-16000); });
  createInterface({input:worker.stdout}).on('line', line => {
    try { events.push(JSON.parse(line)); } catch { stderr += line + '\n'; }
  });
  const deadline = setTimeout(() => worker.kill('SIGKILL'), 45000);
  const exit = await new Promise(resolve => {
    worker.on('error', error => { stderr += error.message + '\n'; });
    worker.once('close', (code, signal) => resolve({code, signal}));
    worker.stdin.end(commands.map(request => JSON.stringify(request)).join('\n') + '\n');
  });
  clearTimeout(deadline);
  const sessions = events.filter(event => event.type === 'environment_ready');
  const results = expected.map((scenario, i) => {
    const request = commands[i];
    const replies = events.filter(event => event.type === 'received' && event.payload.requestId === request.requestId);
    const actual = replies[0]?.payload ?? null;
    return {...scenario, request, actual, passed:replies.length === 1 &&
      actual?.status === scenario.expected && actual?.command === request.command};
  });
  const passed = exit.code === 0 && sessions.length === 1 && results.every(result => result.passed);
  const directory = process.env.RESULTS_DIR || 'fleet-results';
  await mkdir(directory, {recursive:true});
  await writeFile(join(directory, group.id + '.json'), JSON.stringify({
    group, pack:selectedPack(group), sessionId, runner:process.env.FLEET_RUNNER || hostname(),
    job:process.env.FLEET_JOB || null, mode, startedAt, finishedAt:new Date().toISOString(),
    revision, catalogSha256:digest, environmentStarts:sessions.length, exit, passed, results, events, stderr,
  }, null, 2) + '\n');
  if (!passed) process.exitCode = 1;
}

async function merge(directory) {
  assert.ok(directory);
  const files = (await readdir(directory)).filter(file => file.endsWith('.json') && file !== 'summary.json');
  assert.deepEqual(files.sort(), plan.map(group => group.id + '.json').sort());
  const reports = await Promise.all(plan.map(async group => {
    const report = JSON.parse(await readFile(join(directory, group.id + '.json')));
    assert.deepEqual(report.group, group);
    assert.deepEqual(report.pack, selectedPack(group));
    assert.equal(report.revision, revision);
    assert.equal(report.catalogSha256, digest);
    assert.equal(report.environmentStarts, 1);
    assert.equal(report.passed, true);
    assert.equal(report.mode, mode);
    assert.deepEqual(report.results.map(({id, route, expected, passed}) => ({id, route, expected, passed})),
      cases(group).map(scenario => ({...scenario, passed:true})));
    return report;
  }));
  assert.equal(new Set(reports.map(report => report.sessionId)).size, plan.length);
  if (mode === 'transport') {
    const prefix = process.env.FLEET_JOB_PREFIX;
    assert.ok(prefix, 'Missing workflow execution identity');
    for (const report of reports) assert.equal(report.job, prefix + ':' + report.group.id);
  }
  const summary = {
    mode, revision, catalogSha256:digest, groups:reports.length,
    matrixJobs:new Set(reports.map(report => report.job).filter(Boolean)).size,
    reportedHostnames:new Set(reports.map(report => report.runner)).size,
    environmentStarts: reports.reduce((total, report) => total + report.environmentStarts, 0),
    passedCases:reports.reduce((total, report) => total + report.results.length, 0),
  };
  await writeFile(join(directory, 'summary.json'), JSON.stringify(summary, null, 2) + '\n');
  console.log(JSON.stringify(summary));
}
