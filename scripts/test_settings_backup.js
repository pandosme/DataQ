const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

const source = fs.readFileSync(path.join(__dirname, '../app/html/js/settings-backup.js'), 'utf8');

function setup(failAt, serial = 'ACCC8E123456') {
    const calls = [];
    let downloaded;
    let filename;
    const settings = { WS_Port: 1884, WSS_Port: 443, tls: false,
        scene: { confidence: 40, rotation: 0 }, markers: [] };
    const mqtt = {
        address: 'broker', port: '1883', user: 'user', password: 'secret',
        passwordSet: true, clientID: '', preTopic: 'dataq', tls: true, verify: true,
        payload: { name: 'camera', location: 'front' }
    };
    const context = vm.createContext({
        Blob: class { constructor(parts) { downloaded = JSON.parse(parts[0]); } },
        URL: { createObjectURL: () => 'blob:backup', revokeObjectURL() {} },
        document: { createElement: () => ({ click() { filename = this.download; } }) },
        setTimeout() {},
        fetch: async (url, options) => {
            calls.push({ url, options });
            if (calls.length === failAt) return { ok: false, status: 500 };
            return { ok: true, json: async () => url === 'settings' ? settings :
                url === 'app' ? { device: { serial } } : mqtt };
        }
    });
    vm.runInContext(source, context);
    return { context, calls, settings, mqtt, backup: () => downloaded, filename: () => filename };
}

test('download excludes MQTT passwords and exports both settings sections', async () => {
    const env = setup();
    await env.context.downloadSettingsBackup();
    const backup = env.backup();
    assert.deepEqual(backup.settings, { scene: env.settings.scene, markers: [] });
    assert.deepEqual(backup.legacySettings, { WS_Port: 1884, WSS_Port: 443, tls: false });
    assert.equal(env.filename(), 'DataQ_Settings_ACCC8E123456.json');
    assert.equal(backup.mqtt.address, 'broker');
    assert.equal('password' in backup.mqtt, false);
    assert.equal('passwordSet' in backup.mqtt, false);
    assert.equal(backup.mqtt.payload.name, 'camera');
    assert.deepEqual(env.calls.map(call => call.url), ['settings', 'mqtt', 'app']);
    assert.ok(env.calls.every(call => call.options === undefined));
});

test('download reports invalid or missing device serial without creating a file', async () => {
    const env = setup(undefined, '../invalid');
    await assert.rejects(env.context.downloadSettingsBackup(), /serial number/);
    assert.equal(env.filename(), undefined);
});

test('download reports request failures without creating a file', async () => {
    const env = setup(2);
    await assert.rejects(env.context.downloadSettingsBackup(), /mqtt: HTTP 500/);
    assert.equal(env.filename(), undefined);
});
