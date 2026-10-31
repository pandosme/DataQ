const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');

const appRoot = path.join(__dirname, '../app');
const read = name => fs.readFileSync(path.join(appRoot, name), 'utf8');

test('uses a lowercase DataHub application identity while preserving the display name', () => {
    const manifest = JSON.parse(read('manifest.json'));
    assert.equal(manifest.acapPackageConf.setup.appName, 'dataq');
    assert.equal(manifest.acapPackageConf.setup.friendlyName, 'DataQ');
    assert.match(read('main.c'), /^#define APP_PACKAGE "dataq"\r?$/m);
    assert.match(read('Makefile'), /^PROG1\s*=\s*dataq\r?$/m);
    assert.equal(manifest.resources.deviceDataHub.enabled, true);
});

test('preserves the lowercase MQTT topic prefix independently of the app identity', () => {
    assert.equal(JSON.parse(read('settings/mqtt.json')).preTopic, 'dataq');
});
