import { spawn } from 'node:child_process';
import { createHash, randomUUID } from 'node:crypto';
import { mkdir, readFile, writeFile } from 'node:fs/promises';
import { createInterface } from 'node:readline';
import { dirname, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const root = dirname(fileURLToPath(import.meta.url));
const [mode, casePath = resolve(root, 'case.json')] = process.argv.slice(2);
if (!['demo', 'transport'].includes(mode)) {
  console.error('Usage: node run.mjs demo|transport [case.json]');
  process.exit(2);
}

const input = await readFile(casePath);
const scenario = JSON.parse(input);
if (typeof scenario.id !== 'string' || !scenario.id ||
    !scenario.request || typeof scenario.request.command !== 'string' ||
    !scenario.expected || Array.isArray(scenario.expected) ||
    Object.keys(scenario.expected).length === 0 ||
    !Number.isInteger(scenario.timeoutMs) || scenario.timeoutMs < 1 ||
    scenario.timeoutMs > 120000) {
  throw new Error('Invalid case configuration');
}

const runId = randomUUID();
const directory = resolve(process.env.RESULTS_DIR ?? 'results', runId);
await mkdir(directory, { recursive: true });
await writeFile(resolve(directory, 'case.json'), input);
const startedAt = new Date().toISOString();
const results = await Promise.all(['ros2', 'mqtt', 'ros2', 'mqtt'].map(execute));
const passed = results.every(result => result.passed);
await save('summary.json', {
  runId, startedAt, finishedAt: new Date().toISOString(), mode, passed,
  runnerVersion: '0.1.0', nodeVersion: process.version,
  caseId: scenario.id, caseSha256: createHash('sha256').update(input).digest('hex'),
  sourceRevision: process.env.SOURCE_REVISION || null, results,
});
console.log(directory);
process.exitCode = passed ? 0 : 1;

async function save(name, value) {
  await writeFile(resolve(directory, name), JSON.stringify(value, null, 2) + '\n');
}

async function execute(transport, slot) {
  const started = Date.now();
  const namespace = 'run_' + runId.replaceAll('-', '') + '_' + slot;
  const reportFile = transport + '-' + slot + '.json';
  const rosDomainId = transport === 'ros2' ? 31 + slot : null;
  const request = { ...scenario.request, requestId: randomUUID() };
  const events = [];
  let stderr = '';
  const args = mode === 'demo'
    ? [resolve(root, 'fixture.mjs'), transport]
    : [resolve(root, 'transport.py'), transport, namespace];
  const worker = spawn(mode === 'demo' ? process.execPath : 'python3', args, {
    env: { ...process.env, ROS_DOMAIN_ID: String(31 + slot) },
    stdio: ['pipe', 'pipe', 'pipe'],
  });
  worker.stderr.setEncoding('utf8').on('data', chunk => {
    stderr = (stderr + chunk).slice(-16000);
  });
  worker.stdin.on('error', error => events.push({ type: 'stdin_error', message: error.message }));
  const lines = createInterface({ input: worker.stdout });
  let response;
  lines.on('line', line => {
    try {
      const event = JSON.parse(line);
      events.push({ ...event, elapsedMs: Date.now() - started });
      if (event.type === 'received' && event.payload?.requestId === request.requestId) {
        response ??= event.payload;
      }
    } catch {
      events.push({ type: 'invalid_worker_output', line });
    }
  });
  let timedOut = false;
  const timer = setTimeout(() => {
    timedOut = true;
    worker.kill('SIGKILL');
  }, scenario.timeoutMs);
  const exit = await new Promise(done => {
    worker.once('error', error => events.push({ type: 'worker_error', message: error.message }));
    worker.once('close', (code, signal) => done({ code, signal }));
    worker.stdin.end(JSON.stringify(request) + '\n');
  });
  clearTimeout(timer);
  const checks = Object.entries({ ...scenario.expected, requestId: request.requestId })
    .map(([field, expected]) => ({
      field, expected, actual: response?.[field] ?? null,
      passed: response !== undefined && Object.hasOwn(response, field) &&
        JSON.stringify(response[field]) === JSON.stringify(expected),
    }));
  const result = {
    transport, slot, namespace, rosDomainId, request, response: response ?? null, timedOut, exit, checks,
    startedAt: new Date(started).toISOString(), finishedAt: new Date().toISOString(),
    durationMs: Date.now() - started,
    passed: !timedOut && exit.code === 0 && checks.every(check => check.passed),
  };
  await save(reportFile, { ...result, events, stderr });
  return { ...result, details: reportFile };
}
