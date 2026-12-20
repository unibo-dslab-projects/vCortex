import assert from 'node:assert/strict'
import { readdirSync, readFileSync } from 'node:fs'
import { test } from 'node:test'

import Ajv2020 from 'ajv/dist/2020.js'

// backend tests keep these files equal to what the backend sends
const schemaDirectory = new URL('../../backend/schema/', import.meta.url)
const scenesDirectory = new URL('../../backend/tests/integration/scenes/', import.meta.url)
const answersDirectory = new URL('../../backend/tests/unit/io/web/answers/', import.meta.url)

const readJson = (url: URL) => JSON.parse(readFileSync(url, 'utf8'))
const ajv = new Ajv2020({ allErrors: true })

function testSavedFilesFollowSchema(schemaName: string, directory: URL, fileNames: string[]) {
  const validate = ajv.compile(readJson(new URL(`${schemaName}.schema.json`, schemaDirectory)))

  for (const fileName of fileNames) {
    test(`${fileName} follows the ${schemaName} schema`, () => {
      const isValid = validate(readJson(new URL(fileName, directory)))
      assert.ok(isValid, JSON.stringify(validate.errors, null, 2))
    })
  }
}

const sceneTwinFiles = readdirSync(scenesDirectory).filter((fileName) => fileName.endsWith('.json'))
test('there are saved twins to check', () => {
  assert.notEqual(sceneTwinFiles.length, 0)
})
testSavedFilesFollowSchema('twin', scenesDirectory, sceneTwinFiles)
testSavedFilesFollowSchema('formats', answersDirectory, ['formats.json'])
testSavedFilesFollowSchema('settings', answersDirectory, ['settings.json'])
testSavedFilesFollowSchema('status', answersDirectory, [
  'status.json',
  'status_before_first_run.json',
])
