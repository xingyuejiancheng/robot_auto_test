import assert from 'node:assert/strict';
import test from 'node:test';
import { verifyMotion, verifyWorldMotion } from '../src/telemetry.mjs';

const goal = { x: 1, y: 0, yaw: -Math.PI };
const motion = {
  plugin: 'test', trajectory: [[2, 0, 0], [3, 0.9, 0]], pathLengthM: 0.9,
  odomSamples: 2, simSec: 1, moved: true, endPose: [0.9, 0, Math.PI],
  positionErrorM: 0.1, yawErrorRad: 0,
};
test('verify measured distance, endpoint and wrapped heading', () => {
  verifyMotion(goal, motion, 'test');
  for (const change of [
    { plugin: 'other' }, { pathLengthM: 1 }, { odomSamples: 1 }, { simSec: 0 },
    { trajectory: [[2, 0, 0], [2, 0.9, 0]] }, { positionErrorM: 0 }, { yawErrorRad: 0.5 },
  ]) assert.throws(() => verifyMotion(goal, { ...motion, ...change }, 'test'));
});

test('Gazebo world pose must independently show motion and match reported errors', () => {
  const truth = {
    worldTrajectory: [[1, 0, 0, 0], [2, 0.9, 0, Math.PI]],
    worldErrorM: 0.1, worldYawErrorRad: 0,
  };
  verifyWorldMotion(goal, truth);
  for (const change of [
    { worldErrorM: 0 }, { worldYawErrorRad: 1 },
    { worldTrajectory: [[1, 0.9, 0, 0], [2, 0.9, 0, Math.PI]] },
    { worldTrajectory: [[2, 0, 0, 0], [1, 0.9, 0, Math.PI]] },
  ]) assert.throws(() => verifyWorldMotion(goal, { ...truth, ...change }));
});
