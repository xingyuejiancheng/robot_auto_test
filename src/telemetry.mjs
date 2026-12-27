import assert from 'node:assert/strict';

export function verifyMotion(request, actual, plugin) {
  assert.equal(actual.plugin, plugin);
  const points = actual.trajectory;
  assert.ok(Array.isArray(points) && points.length >= 2);
  assert.equal(actual.odomSamples, points.length);
  let length = 0;
  for (const [i, point] of points.entries()) {
    assert.ok(point.length === 3 && point.every(Number.isFinite));
    if (!i) continue;
    const [time, x, y] = points[i - 1];
    assert.ok(point[0] > time);
    length += Math.hypot(point[1] - x, point[2] - y);
  }
  assert.ok(Math.abs(length - actual.pathLengthM) < 1e-6);
  assert.ok(length > 0.15 && actual.simSec > 0 && actual.moved);
  const [x, y, yaw] = actual.endPose;
  assert.ok([x, y, yaw].every(Number.isFinite));
  const angle = yaw - request.yaw;
  assert.ok(Math.abs(Math.hypot(x - request.x, y - request.y) - actual.positionErrorM) < 1e-6);
  assert.ok(Math.abs(Math.abs(Math.atan2(Math.sin(angle), Math.cos(angle))) - actual.yawErrorRad) < 1e-6);
}
