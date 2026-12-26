import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { createHash, randomUUID } from 'node:crypto';
import { createInterface } from 'node:readline';
import { fileURLToPath } from 'node:url';
import { isDeepStrictEqual as equal } from 'node:util';
import { readFile, writeFile } from 'node:fs/promises';

export const hash = (bytes) => createHash('sha256').update(bytes).digest('hex');
export const read = async (path) => JSON.parse(await readFile(path));
export const save = (path, value) => writeFile(path, JSON.stringify(value, null, 2) + '\n');
export const revision = process.env.SOURCE_REVISION || null;
const object = (x) => x && typeof x === 'object' && !Array.isArray(x);
const text = (x) => typeof x === 'string' && x.trim().length > 0;
export function timeout(n) {
  assert.ok(Number.isInteger(n) && n >= 1 && n <= 600000, 'Invalid timeoutMs');
  return n;
}

export function steps(scenario) {
  assert.ok(text(scenario.id));
  const list = scenario.steps ?? [scenario];
  assert.ok(Array.isArray(list) && list.length);
  const seen = new Set();
  return list.map(({ id, request, expected, timeoutMs, limits = {} }) => {
    assert.ok(text(id) && !seen.has(id), 'Invalid or duplicate step id');
    seen.add(id);
    assert.ok(object(request) && text(request.command) && !('requestId' in request));
    assert.ok(object(expected) && Object.keys(expected).length && !('requestId' in expected));
    assert.ok(object(limits) && Object.values(limits).every(Number.isFinite));
    return { id, request, expected, limits, timeoutMs: timeout(timeoutMs ?? scenario.timeoutMs) };
  });
}

// Rebuild every assertion from the original specification and wire payload.
export function evaluate(spec, request, actual) {
  const checks = Object.entries({ ...spec.expected, requestId: request.requestId }).map(
    ([field, expected]) => ({
      field,
      expected,
      actual: actual?.[field] ?? null,
      passed: !!actual && Object.hasOwn(actual, field) && equal(actual[field], expected),
    }),
  );
  for (const [field, max] of Object.entries(spec.limits)) {
    const value = actual?.[field];
    checks.push({
      field,
      max,
      actual: value ?? null,
      passed: Number.isFinite(value) && value <= max,
    });
  }
  return { id: spec.id, request, actual, checks, passed: checks.every((c) => c.passed) };
}

export function verify(session, specs, ids = new Set()) {
  assert.deepEqual(session.exit, { code: 0, signal: null });
  assert.equal(session.status, 'PASS');
  assert.equal(session.timedOut, false);
  assert.equal(session.passed, true);
  assert.equal(session.environmentStarts, 1);
  assert.equal(session.results.length, specs.length);
  let last = 0;
  for (const e of session.events) {
    assert.ok(
      Number.isFinite(e.elapsedMs) && e.elapsedMs >= last && e.elapsedMs <= session.durationMs,
    );
    last = e.elapsedMs;
    if (e.type === 'ignored') assert.ok(['duplicate', 'unmatched'].includes(e.reason));
  }
  const events = session.events.filter((e) => e.type !== 'ignored');
  assert.deepEqual(
    events.map((e) => e.type),
    ['environment_ready', ...specs.flatMap(() => ['sent', 'received'])],
  );
  assert.equal(events[0].payload.transport, session.transport);
  for (const [i, spec] of specs.entries()) {
    const sent = events[2 * i + 1],
      received = events[2 * i + 2];
    const request = sent.payload;
    assert.match(request.requestId, /^[a-f0-9-]{36}$/);
    assert.ok(!ids.has(request.requestId), 'Repeated requestId');
    ids.add(request.requestId);
    assert.deepEqual(request, { ...spec.request, requestId: request.requestId });
    assert.ok(received.elapsedMs - sent.elapsedMs <= spec.timeoutMs);
    const result = evaluate(spec, request, received.payload);
    assert.ok(result.passed, 'Response violates scenario');
    assert.deepEqual(session.results[i], result);
  }
}

export async function execute(target, specs) {
  const { mode, transport, namespace, rosDomainId } = target;
  const startedAt = new Date().toISOString(),
    start = performance.now();
  const elapsed = () => Math.round(performance.now() - start);
  const demo = mode === 'demo';
  const script = fileURLToPath(
    new URL(demo ? '../fixture.mjs' : '../transport.py', import.meta.url),
  );
  const worker = spawn(demo ? process.execPath : 'python3', [script, transport, namespace], {
    env: {
      ...process.env,
      ROS_DOMAIN_ID: String(rosDomainId ?? 0),
      TARGET_JSON: JSON.stringify(target),
    },
  });
  const events = [],
    results = [];
  let stderr = '',
    timer,
    killTimer,
    timedOut = false,
    pending,
    failed = false,
    closed = false;
  const record = (e) => events.push({ ...e, elapsedMs: elapsed() });
  function fail(error) {
    failed = true;
    record({ type: 'error', message: String(error) });
    worker.kill('SIGTERM');
  }
  function arm(ms) {
    clearTimeout(timer);
    timer = setTimeout(() => {
      timedOut = true;
      fail('deadline exceeded');
      killTimer = setTimeout(() => worker.kill('SIGKILL'), 3000);
    }, ms);
  }
  function next() {
    const spec = specs[results.length];
    if (!spec || results.at(-1)?.passed === false) {
      closed = true;
      worker.stdin.end();
      arm(5000);
      return;
    }
    pending = { ...spec.request, requestId: randomUUID() };
    worker.stdin.write(JSON.stringify({ request: pending, timeoutMs: spec.timeoutMs }) + '\n');
    arm(spec.timeoutMs);
  }
  arm(target.startupMs ?? 20000);
  worker.on('error', fail);
  worker.stdin.on('error', fail);
  worker.stderr.on('data', (chunk) => {
    stderr = (stderr + chunk).slice(-16000);
  });
  let ready = 0,
    sent = false;
  createInterface({ input: worker.stdout }).on('line', (line) => {
    if (failed) return;
    try {
      const e = JSON.parse(line);
      record(e);
      if (e.type === 'ignored') return;
      assert.ok(!closed);
      if (e.type === 'environment_ready') {
        assert.equal(++ready, 1);
        assert.equal(e.payload.transport, transport);
        next();
      } else if (e.type === 'sent') {
        assert.ok(pending && !sent);
        assert.deepEqual(e.payload, pending);
        sent = true;
      } else if (e.type === 'received') {
        assert.ok(sent && pending && e.payload.requestId === pending.requestId);
        results.push(evaluate(specs[results.length], pending, e.payload));
        pending = null;
        sent = false;
        next();
      } else throw Error('Unexpected worker event');
    } catch (error) {
      fail(error);
    }
  });
  const exit = await new Promise((resolve) =>
    worker.once('close', (code, signal) => resolve({ code, signal })),
  );
  clearTimeout(timer);
  clearTimeout(killTimer);
  const status =
    timedOut || exit.code === 124
      ? 'TIMEOUT'
      : !ready
        ? 'BLOCKED'
        : failed || exit.code !== 0 || !closed
          ? 'ERROR'
          : results.some((r) => !r.passed)
            ? 'FAIL'
            : 'PASS';
  return {
    transport,
    namespace,
    rosDomainId,
    startedAt,
    finishedAt: new Date().toISOString(),
    durationMs: elapsed(),
    status,
    passed: status === 'PASS',
    environmentStarts: ready,
    results,
    events,
    stderr,
    exit,
    timedOut: status === 'TIMEOUT',
  };
}
