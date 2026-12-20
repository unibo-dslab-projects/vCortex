import assert from 'node:assert/strict'
import { readdirSync, readFileSync } from 'node:fs'
import { test } from 'node:test'

import Ajv2020 from 'ajv/dist/2020.js'

// the backend integration test checks these files against the real twin, so they show what it sends
const scenesDirectory = new URL('../../backend/tests/integration/scenes/', import.meta.url)
const schemaFile = new URL('../../backend/schema/twin.schema.json', import.meta.url)

const readJson = (url: URL) => JSON.parse(readFileSync(url, 'utf8'))
const validateTwin = new Ajv2020({ allErrors: true }).compile(readJson(schemaFile))
const sceneTwinFiles = readdirSync(scenesDirectory).filter((name) => name.endsWith('.json'))

test('there are saved twins to check', () => {
  assert.notEqual(sceneTwinFiles.length, 0)
})

for (const name of sceneTwinFiles) {
  test(`the saved twin ${name} follows the schema`, () => {
    const isValid = validateTwin(readJson(new URL(name, scenesDirectory)))
    assert.ok(isValid, JSON.stringify(validateTwin.errors, null, 2))
  })
}
