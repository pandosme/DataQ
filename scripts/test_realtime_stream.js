const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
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
