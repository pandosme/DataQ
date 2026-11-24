const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

const html = fs.readFileSync(path.join(__dirname, '../app/html/detections.html'), 'utf8');

function section(start, end) {
    const first = html.indexOf(start);
    const last = html.indexOf(end, first);
    assert(first >= 0 && last > first);
    return html.slice(first, last);
}

test('MQTT WebSocket overlay subscribes and hides inactive objects', () => {
    const drawn = [];
    let client;
    const context = {
        app: { device: { serial: '123' }, mqtt: { address: 'broker', preTopic: 'dataq' },
            settings: { tls: false, WS_Port: 1884, WSS_Port: 443 } },
        location: { protocol: 'https:' },
        MQTT_Client: null,
        updateConnectionStatus() {},
        onConnectionLost() {},
        onFailure() {},
        polyEditor: { redraw(draw) { draw({
            beginPath() {}, stroke() {},
            rect(x) { drawn.push(x); },
            fillText() {}
        }); } },
        Paho: { MQTT: { Client: function (host, port) {
            client = this;
            this.host = host;
            this.port = port;
            this.connect = opts => { this.options = opts; };
            this.subscribe = topic => { this.topic = topic; };
        } } }
    };
    vm.createContext(context);
    vm.runInContext(section('var latestDetections = [];', '/* ── MQTT'), context);
    vm.runInContext(section('function ConnectWebSocketClient()', 'function onFailure('), context);
    context.ConnectWebSocketClient();
    assert.equal(client.host, 'broker');
    assert.equal(client.port, 443);
    assert.equal(client.options.useSSL, true);
    client.options.onSuccess();
    assert.equal(client.topic, 'dataq/detections/123');
    client.onMessageArrived({ payloadString: JSON.stringify({ list: [
        { x: 1, active: true }, { x: 2, active: false },
        { x: 3, active: 0 }, { x: 4, active: 'false' },
        { x: 5, active: '0' }, null, { x: 6 }
    ] }) });
    assert.deepEqual(drawn, [1, 6]);
    client.onMessageArrived({ payloadString: '{"list":{}}' });
    assert.equal(context.latestDetections.length, 0);
});

test('label changes preserve excluded labels not present in the VOD inventory', () => {
    let change, request;
    const context = {
        app: { settings: { scene: { ignoreClass: ['Car', 'Trailer'] } } },
        LabelSelector: function (id, labels, selected, callback) { change = callback; },
        $: { ajax(options) { request = options; } },
        showToast() {}
    };
    vm.createContext(context);
    vm.runInContext(section('function buildLabelSelector(', 'function renderLabelSelector('), context);
    context.buildLabelSelector(['Human', 'Car']);
    change(['Human']);
    assert.deepEqual(JSON.parse(request.data).scene.ignoreClass, ['Trailer', 'Human']);
    assert.equal(typeof request.error, 'function');
});
