import assert from 'node:assert/strict';
import { timeout } from './engine.mjs';
export function targets(mode, runId, config) {
  assert.ok(['demo', 'transport', 'external'].includes(mode));
  if (mode === 'external') {
    assert.ok(
      config && ['mqtt', 'ros2', 'nav2'].includes(config.transport),
      'External target required',
    );
    const {
      transport,
      commandTopic,
      responseTopic,
      host,
      port = 1883,
      qos = 1,
      rosDomainId,
    } = config;
    if (transport !== 'nav2') {
      for (const t of [commandTopic, responseTopic])
        assert.ok(typeof t === 'string' && t && !/[+#\0]/.test(t));
      assert.notEqual(commandTopic, responseTopic);
    }
    if (transport === 'mqtt') {
      assert.ok(
        typeof host === 'string' && host && Number.isInteger(port) && port > 0 && port <= 65535,
      );
      assert.ok([0, 1, 2].includes(qos));
      assert.ok(config.tls === undefined || typeof config.tls === 'boolean');
    } else assert.ok(Number.isInteger(rosDomainId) && rosDomainId >= 0 && rosDomainId <= 232);
    if (config.simGroundTruth !== undefined) {
      assert.ok(typeof config.simGroundTruth === 'boolean' && config.expectedPlugin);
    }
    if (config.expectedPlugin !== undefined) {
      assert.ok(transport === 'nav2' && typeof config.expectedPlugin === 'string' && config.expectedPlugin.length);
    }
    if (transport === 'nav2') {
      for (const v of [config.action, config.frame, config.baseFrame ?? 'base_link'])
        assert.ok(typeof v === 'string' && v);
      assert.equal(typeof (config.useSimTime ?? true), 'boolean');
    }
    timeout(config.startupMs ?? 20000);
    const allowed = [
      'transport',
      'commandTopic',
      'responseTopic',
      'host',
      'port',
      'qos',
      'rosDomainId',
      'startupMs',
      'tls',
      'action',
      'frame',
      'baseFrame',
      'useSimTime',
      'expectedPlugin',
      'simGroundTruth',
    ];
    assert.ok(
      Object.keys(config).every((k) => allowed.includes(k)),
      'Unknown target option',
    );
  } else assert.ok(!config);
  return (
    config
      ? [config]
      : ['ros2', 'mqtt', 'ros2', 'mqtt'].map((transport, i) => ({
          transport,
          rosDomainId: transport === 'ros2' ? 31 + i : null,
        }))
  ).map((t, slot) => ({
    rosDomainId: null,
    ...t,
    mode,
    slot,
    namespace: 'run_' + runId.replaceAll('-', '') + '_' + slot,
  }));
}
