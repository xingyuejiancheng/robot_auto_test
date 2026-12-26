import test from 'node:test';
import assert from 'node:assert/strict';
import { steps, evaluate, execute } from '../src/engine.mjs';
import { targets } from '../src/targets.mjs';

const spec = {
  id: 'metric',
  request: { command: 'navigate' },
  expected: { status: 'SUCCEEDED' },
  limits: { error: 0.25 },
  timeoutMs: 5000,
};
test('metric thresholds require numeric measurements', () => {
  const request = { ...spec.request, requestId: 'a' };
  for (const error of [0.25, 0.26, null, undefined, '0']) {
    assert.equal(
      evaluate(spec, request, { requestId: 'a', status: 'SUCCEEDED', error }).passed,
      error === 0.25,
    );
  }
});
test('invalid cases and unsafe target configuration fail before spawn', () => {
  assert.throws(() => steps({ ...spec, timeoutMs: 0 }));
  assert.throws(() => steps({ ...spec, steps: [spec, spec] }));
  assert.throws(() =>
    targets('external', 'x', {
      transport: 'mqtt',
      host: 'localhost',
      commandTopic: '#',
      responseTopic: 'r',
    }),
  );
  assert.throws(() => targets('external', 'x', null));
});
test('deadline stops session before second command', async () => {
  const first = { ...spec, timeoutMs: 1 };
  const r = await execute(targets('demo', 'r')[0], [first, spec]);
  assert.equal(r.status, 'TIMEOUT');
  assert.equal(r.passed, false);
  assert.ok(r.events.filter((e) => e.type === 'sent').length <= 1);
});
