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
});

test('download reports invalid or missing device serial without creating a file', async () => {
    const env = setup(undefined, '../invalid');
    await assert.rejects(env.context.downloadSettingsBackup(), /serial number/);
    assert.equal(env.filename(), undefined);
});

test('upload restores settings and MQTT payload separately without passwords', async () => {
    const env = setup();
    const backup = { format: 'dataq-settings', version: 1,
        settings: { scene: { confidence: 80 } },
        mqtt: { ...env.mqtt } };
    await env.context.uploadSettingsBackup({ size: 100, text: async () => JSON.stringify(backup) });
    assert.deepEqual(env.calls.map(call => call.url), ['settings', 'settings', 'mqtt', 'mqtt']);
    assert.deepEqual(JSON.parse(env.calls[1].options.body), {
        WS_Port: 1884, WSS_Port: 443, tls: false,
        scene: { confidence: 80, rotation: 0 }, markers: []
    });
    assert.deepEqual(JSON.parse(env.calls[2].options.body), {
        payload: { name: 'camera', location: 'front' }
    });
    const mqtt = JSON.parse(env.calls[3].options.body);
    assert.equal('password' in mqtt, false);
    assert.equal('passwordSet' in mqtt, false);
});

test('restores legacy WebSocket settings from a 3.5.0 backup', async () => {
    const env = setup();
    await env.context.uploadSettingsBackup({
        size: 100,
        text: async () => JSON.stringify({
            format: 'dataq-settings', version: 1,
            settings: { scene: { confidence: 80 } },
            legacySettings: { WS_Port: 9999, WSS_Port: 444, tls: true },
            mqtt: env.mqtt
        })
    });
    assert.deepEqual(JSON.parse(env.calls[1].options.body), {
        WS_Port: 9999, WSS_Port: 444, tls: true,
        scene: { confidence: 80, rotation: 0 }, markers: []
    });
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
