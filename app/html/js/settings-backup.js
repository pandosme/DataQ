'use strict';

const BACKUP_MQTT_KEYS = ['address', 'port', 'user', 'clientID', 'preTopic', 'tls', 'verify', 'payload'];
const LEGACY_SETTINGS_KEYS = ['WS_Port', 'WSS_Port', 'tls'];

function isRecord(value) {
    return value !== null && typeof value === 'object' && !Array.isArray(value);
}

function backupMqtt(mqtt) {
    if (!isRecord(mqtt)) throw new Error('Invalid MQTT settings');
    const result = {};
    for (const key of BACKUP_MQTT_KEYS) {
        if (!Object.prototype.hasOwnProperty.call(mqtt, key))
            throw new Error('Missing MQTT ' + key);
        if (key === 'payload') {
            if (!isRecord(mqtt.payload)) throw new Error('Invalid MQTT payload settings');
            result.payload = {};
            for (const field of ['name', 'location']) {
                if (typeof mqtt.payload[field] !== 'string')
                    throw new Error('Invalid MQTT payload ' + field);
                result.payload[field] = mqtt.payload[field];
            }
        } else {
            const expected = key === 'tls' || key === 'verify' ? 'boolean' : 'string';
            if (typeof mqtt[key] !== expected) throw new Error('Invalid MQTT ' + key);
            result[key] = mqtt[key];
        }
    }
    return result;
}

async function backupRequest(url, options) {
    const response = await fetch(url, options);
    if (!response.ok) throw new Error(url + ': HTTP ' + response.status);
    return response;
}

async function downloadSettingsBackup() {
    const [settingsResponse, mqttResponse, appResponse] = await Promise.all([
        backupRequest('settings'), backupRequest('mqtt'), backupRequest('app')
    ]);
    const currentSettings = await settingsResponse.json();
    if (!isRecord(currentSettings)) throw new Error('Invalid application settings');
    const settings = Object.assign({}, currentSettings);
    const app = await appResponse.json();
    const serial = app && app.device && app.device.serial;
    if (typeof serial !== 'string' || !/^[A-Za-z0-9_-]+$/.test(serial))
        throw new Error('Invalid device serial number');
    const mqtt = backupMqtt(await mqttResponse.json());
    const legacySettings = {};
    for (const key of LEGACY_SETTINGS_KEYS) {
        if (Object.prototype.hasOwnProperty.call(settings, key)) {
            legacySettings[key] = settings[key];
            delete settings[key];
        }
    }
    const blob = new Blob([JSON.stringify({ format: 'dataq-settings', version: 1, settings, mqtt, legacySettings }, null, 2)],
        { type: 'application/json' });
    const url = URL.createObjectURL(blob);
    const link = document.createElement('a');
    link.href = url;
    link.download = 'DataQ_Settings_' + serial + '.json';
    link.click();
    setTimeout(() => URL.revokeObjectURL(url), 0);
}
