import { randomUUID } from 'node:crypto';
import { mkdir, readFile, writeFile } from 'node:fs/promises';
import { resolve } from 'node:path';
import { execute, steps, save, read, revision, hash } from './src/engine.mjs';
import { targets } from './src/targets.mjs';
import { publish } from './src/report.mjs';

const [mode, path = new URL('./case.json', import.meta.url), configPath] = process.argv.slice(2);
const raw = await readFile(path),
  scenario = JSON.parse(raw),
  specs = steps(scenario);
const runId = randomUUID(),
  config = configPath ? await read(configPath) : null;
const slots = targets(mode, runId, config);
if (config?.transport === 'nav2') {
  for (const { request, timeoutMs } of specs) {
    if (
      request.command !== 'navigate' ||
      ![request.x, request.y, request.yaw].every(Number.isFinite) ||
      timeoutMs < 1000
    )
      throw Error('Invalid navigation goal');
  }
}
const dir = resolve(process.env.RESULTS_DIR ?? 'results', runId);
await mkdir(dir, { recursive: true });
await writeFile(resolve(dir, 'case.json'), raw);
const startedAt = new Date().toISOString();
const results = await Promise.all(
  slots.map(async (target) => {
    const { transport, slot } = target;
    const session = await execute(target, specs);
    const first = session.results[0];
    const details = transport + '-' + slot + '.json';
    const { events, stderr, ...summary } = session;
    const row = {
      ...summary,
      slot,
      request: first?.request ?? null,
      response: first?.actual ?? null,
      checks: first?.checks ?? [],
    };
    await save(resolve(dir, details), { ...row, events, stderr });
    return { ...row, details };
  }),
);
const passed = results.every((r) => r.passed);
await save(resolve(dir, 'summary.json'), {
  runId,
  mode,
  config,
  startedAt,
  finishedAt: new Date().toISOString(),
  passed,
  runnerVersion: '0.2.0',
  nodeVersion: process.version,
  caseId: scenario.id,
  caseSha256: hash(raw),
  sourceRevision: revision,
  results,
});
await publish(
  dir,
  await Promise.all(
    results.map(async (r) => ({
      name: scenario.id + ' / ' + r.details,
      ...(await read(resolve(dir, r.details))),
    })),
  ),
);
console.log(dir);
process.exitCode = passed ? 0 : 1;
