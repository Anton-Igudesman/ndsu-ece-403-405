import { strict as assert } from 'node:assert';
import { test } from 'node:test';
import { drawCoordinates } from './drawCoordinates.js';

test('all views address the same voxel', () => {
  assert.deepEqual(drawCoordinates(0, 2, 2 * 8 + 3), { x: 2, y: 3, z: 5 });
  assert.deepEqual(drawCoordinates(1, 3, 2 * 8 + 2), { x: 2, y: 3, z: 5 });
  assert.deepEqual(drawCoordinates(2, 5, 4 * 8 + 2), { x: 2, y: 3, z: 5 });
});

test('view corners follow physical left, front, and top', () => {
  assert.deepEqual(drawCoordinates(0, 7, 0), { x: 7, y: 0, z: 7 });
  assert.deepEqual(drawCoordinates(1, 0, 63), { x: 7, y: 0, z: 0 });
  assert.deepEqual(drawCoordinates(2, 7, 0), { x: 0, y: 7, z: 7 });
  assert.deepEqual(drawCoordinates(2, 0, 63), { x: 7, y: 0, z: 0 });
});
