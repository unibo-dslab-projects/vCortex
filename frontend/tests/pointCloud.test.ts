import assert from 'node:assert/strict'
import { test } from 'node:test'

import { PointCloud } from '../src/scene/pointCloud.ts'

test('an empty map draws nothing', () => {
  const cloud = new PointCloud()
  cloud.reset(new Float32Array(0))
  assert.equal(cloud.object.geometry.drawRange.count, 0)
})

test('an empty map clears the map drawn before', () => {
  const cloud = new PointCloud()
  cloud.reset(new Float32Array([0, 0, 0, 1, 1, 1]))
  cloud.reset(new Float32Array(0))
  assert.equal(cloud.object.geometry.drawRange.count, 0)
})

test('an empty delta on a new map draws nothing', () => {
  const cloud = new PointCloud()
  cloud.upsert(new Float32Array(0), new Uint32Array(0))
  assert.equal(cloud.object.geometry.drawRange.count, 0)
})
