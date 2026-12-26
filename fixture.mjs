import { createInterface } from 'node:readline';
const { profile = 'default', transport } = JSON.parse(process.env.TARGET_JSON);
const routes = { 'trailbot@1.0': 'legacy-loop', 'dockbot@1.0': 'legacy-dock' };
let state = 'IDLE';
const emit = (type, payload) => console.log(JSON.stringify({ type, payload }));
emit('environment_ready', { transport });
for await (const line of createInterface({ input: process.stdin })) {
  const { request } = JSON.parse(line);
  const { command, requestId, route } = request;
  emit('sent', request);
  await new Promise((done) => setTimeout(done, 30));
  const transitions = {
    IDLE: { start: 'RUNNING' },
    RUNNING: { pause: 'PAUSED', cancel: 'CANCELLED' },
    PAUSED: { resume: 'RUNNING', cancel: 'CANCELLED' },
    CANCELLED: { start: 'RUNNING' },
  };
  const next =
    command === 'status'
      ? state
      : command === 'start' && route !== (routes[profile] ?? 'demo-loop')
        ? null
        : Object.hasOwn(transitions[state], command)
          ? transitions[state][command]
          : null;
  if (next) state = next;
  emit('received', { requestId, command, state, status: next ? 'accepted' : 'rejected' });
}
