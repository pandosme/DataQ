'use strict';

const BACKUP_MQTT_KEYS = ['address', 'port', 'user', 'clientID', 'preTopic', 'tls', 'verify', 'payload'];

function isRecord(value) {
    return value !== null && typeof value === 'object' && !Array.isArray(value);
}

function validateJson(value, depth) {
    if (depth > 32) throw new Error('Settings nesting is too deep');
    if (typeof value === 'number' && !Number.isFinite(value))
        throw new Error('Invalid number in settings');
    if (Array.isArray(value)) {
        for (const item of value) validateJson(item, depth + 1);
    } else if (isRecord(value)) {
        for (const key of Object.keys(value)) {
            if (key === '__proto__' || key === 'constructor' || key === 'prototype')
                throw new Error('Invalid key in settings');
            validateJson(value[key], depth + 1);
        }
    }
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

function mergeSettings(current, saved, location) {
    if (Array.isArray(current)) {
        if (!Array.isArray(saved)) throw new Error('Invalid settings at ' + location);
        return saved;
    }
    if (isRecord(current)) {
        if (!isRecord(saved)) throw new Error('Invalid settings at ' + location);
        const result = Object.assign({}, current);
        for (const key of Object.keys(saved)) {
            if (!Object.prototype.hasOwnProperty.call(current, key))
                throw new Error('Unsupported setting: ' + location + '.' + key);
            result[key] = mergeSettings(current[key], saved[key], location + '.' + key);
        }
        return result;
    }
    if (typeof current !== typeof saved || (current === null) !== (saved === null))
        throw new Error('Invalid settings at ' + location);
    return saved;
}

async function backupRequest(url, options) {
    const response = await fetch(url, options);
    if (!response.ok) throw new Error(url + ': HTTP ' + response.status);
    return response;
}

async function downloadSettingsBackup() {
    const [settingsResponse, mqttResponse] = await Promise.all([
        backupRequest('settings'), backupRequest('mqtt')
    ]);
    const settings = await settingsResponse.json();
    if (!isRecord(settings)) throw new Error('Invalid application settings');
    const mqtt = backupMqtt(await mqttResponse.json());
    const blob = new Blob([JSON.stringify({ format: 'dataq-settings', version: 1, settings, mqtt }, null, 2)],
        { type: 'application/json' });
    const url = URL.createObjectURL(blob);
    const link = document.createElement('a');
    link.href = url;
    link.download = 'dataq-settings.json';
    link.click();
    setTimeout(() => URL.revokeObjectURL(url), 0);
}

async function uploadSettingsBackup(file) {
    if (!file || file.size > 2 * 1024 * 1024) throw new Error('Choose a backup smaller than 2 MB');
    const backup = JSON.parse(await file.text());
    if (!isRecord(backup) || backup.format !== 'dataq-settings' || backup.version !== 1 ||
        !isRecord(backup.settings) || !isRecord(backup.mqtt))
        throw new Error('Invalid or unsupported DataQ backup');
    validateJson(backup, 0);

    const currentResponse = await backupRequest('settings');
    const current = await currentResponse.json();
    if (!isRecord(current)) throw new Error('Invalid current application settings');
    const settings = mergeSettings(current, backup.settings, 'settings');
    const mqtt = backupMqtt(backup.mqtt);
    const payload = mqtt.payload;
    delete mqtt.payload;
    const post = data => ({
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(data)
    });

    await backupRequest('settings', post(settings));
    try {
        if (payload) await backupRequest('mqtt', post({ payload }));
        if (Object.keys(mqtt).length) await backupRequest('mqtt', post(mqtt));
    } catch (error) {
        throw new Error('Application settings were restored, but MQTT restore failed: ' + error.message);
    }
}
