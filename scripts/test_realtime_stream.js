const assert = require('node:assert/strict');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const { execFileSync } = require('node:child_process');
const test = require('node:test');
const vm = require('node:vm');

const root = path.join(__dirname, '../app/html');
const source = fs.readFileSync(path.join(root, 'js/realtime.js'), 'utf8');

function load() {
    const streams = [];
    const timers = new Map();
    const messages = [];
    const statuses = [];
    const errors = [];
    const listeners = {};
    let timerId = 0;
    const EventSource = function (url) {
        this.url = url;
        this.close = () => { this.closed = true; };
        streams.push(this);
    };
    EventSource.CLOSED = 2;
    const context = vm.createContext({
        EventSource,
        window: { addEventListener: (name, callback) => { listeners[name] = callback; } },
        console: { error: (...args) => errors.push(args) },
        showToast: (...args) => errors.push(args),
        setTimeout: callback => { timers.set(++timerId, callback); return timerId; },
        clearTimeout: id => timers.delete(id)
    });
    vm.runInContext(source, context);
    const client = context.connectCameraFeed('occupancy', message => messages.push(message),
        status => statuses.push(status));
    return { streams, timers, messages, statuses, errors, listeners, client };
}

test('uses a relative same-origin feed for both HTTP and HTTPS', () => {
    const { streams, statuses } = load();
    assert.equal(streams[0].url, 'realtime/occupancy');
    streams[0].onopen();
    assert.deepEqual(statuses, ['connecting', 'connected']);
});

test('preserves topic metadata and exact MQTT payload strings', () => {
    const { streams, messages } = load();
    const topic = 'custom/nested/occupancy/SERIAL/area';
    const payload = '{\n "occupancy": 2\n}';
    streams[0].onmessage({ data: JSON.stringify({ topic, payload }) });
    assert.equal(messages[0].topic, topic);
    assert.equal(messages[0].destinationName, topic);
    assert.equal(messages[0].payloadString, payload);
});

test('reports malformed events instead of silently accepting them', () => {
    const { streams, errors, statuses } = load();
    streams[0].onmessage({ data: '{"topic":123}' });
    assert.equal(errors.length, 2);
    assert.equal(statuses.at(-1), 'disconnected');
});

test('terminal HTTP failures schedule one retry and replace the stream', () => {
    const { streams, timers } = load();
    streams[0].readyState = 2;
    streams[0].onerror();
    streams[0].onerror();
    assert.equal(timers.size, 1);
    [...timers.values()][0]();
    assert.equal(streams[0].closed, true);
    assert.equal(streams.length, 2);
});

test('transient failures use built-in reconnection and page exit cancels retry', () => {
    const { streams, timers, listeners } = load();
    streams[0].readyState = 0;
    streams[0].onerror();
    assert.equal(timers.size, 0);
    streams[0].readyState = 2;
    streams[0].onerror();
    listeners.pagehide();
    assert.equal(timers.size, 0);
    assert.equal(streams[0].closed, true);
    listeners.pageshow({ persisted: true });
    assert.equal(streams.length, 2);
});

test('all live pages use the required fixed feed with no browser broker client', () => {
    const feeds = {
        index: 'detections', detections: 'detections', paths: 'paths', _paths: 'paths',
        advanced: 'paths', trackers: 'trackers', occupancy: 'occupancy',
        geospace: 'geospace', events: 'events'
    };
    for (const [page, feed] of Object.entries(feeds)) {
        const html = fs.readFileSync(path.join(root, `${page}.html`), 'utf8');
        assert.match(html, /src="js\/realtime.js"/, page);
        assert.ok(html.includes(`connectCameraFeed('${feed}',`), page);
        assert.doesNotMatch(html, /Paho|paho-mqtt|MQTT_Client|WS_Port|WSS_Port/, page);
    }
    const mqtt = fs.readFileSync(path.join(root, 'mqtt.html'), 'utf8');
    assert.doesNotMatch(mqtt, /WebSocket Connection|update_ws|ws_port|wss_port|Paho|paho-mqtt/);
    assert.match(mqtt, /id="mqtt_tls"/);
    for (const file of fs.readdirSync(root).filter(name => name.endsWith('.html'))) {
        const html = fs.readFileSync(path.join(root, file), 'utf8');
        for (const script of html.matchAll(/<script(?:\s[^>]*)?>([\s\S]*?)<\/script>/g)) {
            new vm.Script(script[1], { filename: file });
        }
    }
});

test('MQTT publishing switches do not hide local visualizations', () => {
    const pages = ['detections', 'events', 'occupancy', 'paths', '_paths', 'trackers', 'geospace'];
    for (const page of pages) {
        const html = fs.readFileSync(path.join(root, `${page}.html`), 'utf8');
        assert.doesNotMatch(html, /classList\.toggle\('hidden',\s*!.*settings\.publish/);
        assert.match(html, /switch-label">Publish to MQTT</);
    }
    const detections = fs.readFileSync(path.join(root, 'detections.html'), 'utf8');
    assert.doesNotMatch(detections, /setPublishToolsVisible/);
});

test('accepts camera proxy paths for each realtime feed and rejects other paths', () => {
    const source = fs.readFileSync(path.join(__dirname, '../app/RealtimeStream.c'), 'utf8');
    const start = source.indexOf('enum { DETECTIONS');
    const end = source.indexOf('static void log_rejected_request', start);
    assert.ok(start >= 0 && end > start);
    const directory = fs.mkdtempSync(path.join(os.tmpdir(), 'dataq-realtime-test-'));
    try {
        const input = path.join(directory, 'routes.c');
        const executable = path.join(directory, 'routes');
        fs.writeFileSync(input, `
#include <assert.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
${source.slice(start, end)}
int main(void) {
    assert(request_feeds("/local/dataq/realtime/detections") == DETECTIONS);
    assert(request_feeds("/local/DataQ/realtime/detections") == DETECTIONS);
    assert(request_feeds("/realtime/paths") == PATHS);
    assert(request_feeds("/trackers") == TRACKERS);
    assert(request_feeds("/occupancy") == OCCUPANCY);
    assert(topic_feed("custom/nested/occupancy-objects/serial", "serial") == 0);
    assert(topic_feed("custom/nested/occupancy/serial/area", "serial") == OCCUPANCY);
    assert(request_feeds("/geospace") == (TRACKERS | GEOSPACE));
    assert(request_feeds("/events") == EVENTS);
    assert(request_feeds("/local/other/realtime/detections") == 0);
    assert(request_feeds("/local/dataq/realtime/detections/extra") == 0);
    assert(request_feeds(NULL) == 0);
    return 0;
}
`);
        execFileSync('cc', ['-std=c99', '-Wall', '-Wextra', '-Werror', input, '-o', executable]);
        execFileSync(executable);
    } finally {
        fs.rmSync(directory, { recursive: true, force: true });
    }
});

test('matches the original proxy host without accepting later hosts in the chain', () => {
    const source = fs.readFileSync(path.join(__dirname, '../app/RealtimeStream.c'), 'utf8');
    const start = source.indexOf('static int same_origin_request(');
    const end = source.indexOf('static int stream_request(', start);
    assert.ok(start >= 0 && end > start);
    const directory = fs.mkdtempSync(path.join(os.tmpdir(), 'dataq-proxy-origin-'));
    try {
        const input = path.join(directory, 'origin.c');
        const executable = path.join(directory, 'origin');
        fs.writeFileSync(input, `
#include <assert.h>
#include <stddef.h>
#include <string.h>
#include <strings.h>
struct mg_connection { const char *origin, *referer, *host, *forwarded_host; };
static const char *mg_get_header(const struct mg_connection *c, const char *name) {
    if (strcmp(name, "Origin") == 0) return c->origin;
    if (strcmp(name, "Referer") == 0) return c->referer;
    if (strcmp(name, "X-Forwarded-Host") == 0) return c->forwarded_host;
    if (strcmp(name, "Host") == 0) return c->host;
    return NULL;
}
${source.slice(start, end)}
int main(void) {
    struct mg_connection c = {
        .referer = "http://box.internal/local/dataq/detections.html",
        .host = "localhost:39081",
        .forwarded_host = "box.internal, axisdax-bdc6ba2ddaf8, 127.0.0.3"
    };
    assert(same_origin_request(&c));
    c.forwarded_host = "  BOX.INTERNAL \\t, internal";
    assert(same_origin_request(&c));
    c.forwarded_host = "other.internal, box.internal";
    assert(!same_origin_request(&c));
    c.forwarded_host = ", box.internal";
    assert(!same_origin_request(&c));
    c.forwarded_host = NULL;
    c.host = "box.internal";
    assert(same_origin_request(&c));
    c.origin = "http://other.internal";
    assert(!same_origin_request(&c));
    c.origin = NULL;
    c.referer = NULL;
    assert(!same_origin_request(&c));
    return 0;
}
`);
        execFileSync('cc', ['-std=c99', '-Wall', '-Wextra', '-Werror', input, '-o', executable]);
        execFileSync(executable);
    } finally {
        fs.rmSync(directory, { recursive: true, force: true });
    }
});

test('uses an admin-protected reverse proxy and removes obsolete WebSocket settings', () => {
    const appRoot = path.join(__dirname, '../app');
    const manifest = JSON.parse(fs.readFileSync(path.join(appRoot, 'manifest.json'), 'utf8'));
    const settings = JSON.parse(fs.readFileSync(path.join(appRoot, 'settings/settings.json'), 'utf8'));
    const proxy = manifest.acapPackageConf.configuration.reverseProxy;

    assert.deepEqual(proxy, [{
        apiPath: 'realtime',
        target: 'http://localhost:39081/',
        access: 'admin'
    }]);
    assert.ok(manifest.acapPackageConf.configuration.httpConfig.some(
        entry => entry.name === 'occupancyhistory' && entry.access === 'admin' && entry.type === 'fastCgi'));
    assert.equal('WS_Port' in settings, false);
    assert.equal('WSS_Port' in settings, false);
    assert.equal('tls' in settings, false);

    const mqtt = fs.readFileSync(path.join(root, 'mqtt.html'), 'utf8');
    assert.match(mqtt, /id="mqtt_address"/);
    assert.match(mqtt, /id="mqtt_tls"/);
});

test('uses the lowercase package identity consistently with DataHub', () => {
    const appRoot = path.join(__dirname, '../app');
    const manifest = JSON.parse(fs.readFileSync(path.join(appRoot, 'manifest.json'), 'utf8'));
    assert.equal(manifest.acapPackageConf.setup.appName, 'dataq');
    assert.equal(manifest.acapPackageConf.setup.friendlyName, 'DataQ');
    assert.match(fs.readFileSync(path.join(appRoot, 'Makefile'), 'utf8'), /^PROG1\s*=\s*dataq\r?$/m);
    assert.match(fs.readFileSync(path.join(appRoot, 'main.c'), 'utf8'), /^#define APP_PACKAGE "dataq"\r?$/m);
    assert.equal(manifest.resources.deviceDataHub.enabled, true);
});
