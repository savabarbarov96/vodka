import assert from 'node:assert/strict'
import test from 'node:test'
import { dualsenseFields, launchFields } from '../src/controls.ts'

test('Native gyro exposes activation, driving mode, gravity space, sensitivity, stabilization, and acceleration options', () => {
  const keys = dualsenseFields.filter(key => key.startsWith('dsGyro'))
  assert.deepEqual(keys, [
    'dsGyro', 'dsGyroActivation', 'dsGyroDriving', 'dsGyroSpace', 'dsGyroX', 'dsGyroY',
    'dsGyroInvertY', 'dsGyroSmoothing', 'dsGyroTightening', 'dsGyroDeadzone', 'dsGyroAccel',
  ])
  const fields = keys.map(key => launchFields.find(field => field.key === key))
  assert.deepEqual(
    fields.map(field => field.control),
    ['toggle', 'select', 'select', 'select', 'integer', 'integer', 'toggle', 'integer', 'decimal', 'decimal', 'decimal'],
  )
  assert.equal(fields[0].label, 'Gyroscope Aiming')
  assert.deepEqual(fields[1].choices.map(([value]) => value), ['l2_hold', 'weapon', 'l2_or_weapon', 'always_on'])
  assert.deepEqual(fields[2].choices.map(([value]) => value), ['r3_toggle', 'l2_hold', 'off'])
  assert.deepEqual(fields[3].choices.map(([value]) => value), ['player', 'world', 'local'])
  for (const axis of fields.slice(4, 6)) {
    assert.deepEqual([axis.min, axis.max, axis.unit], [1, 300, '%'])
  }
  assert.deepEqual([fields[7].min, fields[7].max, fields[7].unit], [0, 50, 'ms'])
  assert.deepEqual([fields[8].min, fields[8].max, fields[8].unit], [0, 20, '°/s'])
  assert.deepEqual([fields[9].min, fields[9].max, fields[9].unit], [0, 5, '°/s'])
  assert.deepEqual([fields[10].min, fields[10].max, fields[10].unit], [1, 4, '×'])
})
