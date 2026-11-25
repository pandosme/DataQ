const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

const source = fs.readFileSync(path.join(__dirname, '../app/html/js/settings-backup.js'), 'utf8');

function setup(failAt) {
    const calls = [];
    let downloaded;
    const settings = { scene: { confidence: 40, rotation: 0 }, markers: [] };
    const mqtt = {
        address: 'broker', port: '1883', user: 'user', password: 'secret',
        passwordSet: true, clientID: '', preTopic: 'dataq', tls: true, verify: true,
        payload: { name: 'camera', location: 'front' }
    };
    const context = vm.createContext({
        Blob: class { constructor(parts) { downloaded = JSON.parse(parts[0]); } },
        URL: { createObjectURL: () => 'blob:backup', revokeObjectURL() {} },
        document: { createElement: () => ({ click() {} }) },
        setTimeout() {},
        fetch: async (url, options) => {
            calls.push({ url, options });
            if (calls.length === failAt) return { ok: false, status: 500 };
            return { ok: true, json: async () => url === 'settings' ? settings : mqtt };
        }
    });
    vm.runInContext(source, context);
    return { context, calls, settings, mqtt, backup: () => downloaded };
}

test('download excludes MQTT passwords and exports both settings sections', async () => {
    const env = setup();
    await env.context.downloadSettingsBackup();
    const backup = env.backup();
    assert.deepEqual(backup.settings, env.settings);
    assert.equal(backup.mqtt.address, 'broker');
    assert.equal('password' in backup.mqtt, false);
    assert.equal('passwordSet' in backup.mqtt, false);
    assert.equal(backup.mqtt.payload.name, 'camera');
});

test('upload restores settings and MQTT payload separately without passwords', async () => {
    const env = setup();
    const backup = { format: 'dataq-settings', version: 1,
        settings: { scene: { confidence: 80 } },
        mqtt: { ...env.mqtt } };
    await env.context.uploadSettingsBackup({ size: 100, text: async () => JSON.stringify(backup) });
    assert.deepEqual(env.calls.map(call => call.url), ['settings', 'settings', 'mqtt', 'mqtt']);
    assert.deepEqual(JSON.parse(env.calls[1].options.body), {
        scene: { confidence: 80, rotation: 0 }, markers: []
    });
    assert.deepEqual(JSON.parse(env.calls[2].options.body), {
        payload: { name: 'camera', location: 'front' }
    });
    const mqtt = JSON.parse(env.calls[3].options.body);
    assert.equal('password' in mqtt, false);
    assert.equal('passwordSet' in mqtt, false);
});

test('invalid backups fail before changing settings', async () => {
    const env = setup();
    const file = value => ({ size: 100, text: async () => JSON.stringify(value) });
    await assert.rejects(env.context.uploadSettingsBackup(file({ format: 'wrong' })), /Invalid/);
    assert.equal(env.calls.length, 0);
    await assert.rejects(env.context.uploadSettingsBackup(file({
        format: 'dataq-settings', version: 1, settings: { scene: { confidence: 'bad' } }, mqtt: {}
    })), /Invalid settings/);
    assert.equal(env.calls.length, 1);
    assert.equal(env.calls[0].options, undefined);
});

test('reports when MQTT restore fails after application settings were saved', async () => {
    const env = setup(3);
    await assert.rejects(env.context.uploadSettingsBackup({
        size: 100,
        text: async () => JSON.stringify({
            format: 'dataq-settings', version: 1, settings: env.settings, mqtt: env.mqtt
        })
    }), /Application settings were restored, but MQTT restore failed/);
});
