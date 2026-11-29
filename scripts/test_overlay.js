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

test('SSE detection feed draws active objects and hides inactive objects', () => {
    const drawn = [];
    const context = {
        polyEditor: { redraw(draw) { draw({
            beginPath() {}, stroke() {},
            rect(x) { drawn.push(x); },
            fillText() {}
        }); } },
    };
    vm.createContext(context);
    vm.runInContext(section('var latestDetections = [];', '/* ── Video'), context);
    context.onMessageArrived({ payloadString: JSON.stringify({ list: [
        { x: 1, active: true }, { x: 2, active: false },
        { x: 3, active: 0 }, { x: 4, active: 'false' },
        { x: 5, active: '0' }, null, { x: 6 }
    ] }) });
    assert.deepEqual(drawn, [1, 6]);
    context.onMessageArrived({ payloadString: '{"list":{}}' });
    assert.equal(context.latestDetections.length, 0);
});

test('occupancy updates reported data without drawing detection overlays', () => {
    const occupancy = fs.readFileSync(path.join(__dirname, '../app/html/occupancy.html'), 'utf8');
    const first = occupancy.indexOf('function onMessageArrived(message)');
    const last = occupancy.indexOf('/* ─────────────────────────────────────────────────────────────────── */', first);
    assert(first >= 0 && last > first);
    assert.doesNotMatch(occupancy, /liveDetections/);
    let updates = 0;
    const context = {
        occupancyDashboard: { schedule() { updates++; } }
    };
    vm.createContext(context);
    vm.runInContext(occupancy.slice(first, last), context);
    context.onMessageArrived({
        topic: 'custom/nested/occupancy-objects/serial',
        payloadString: JSON.stringify({ list: [{ id: 'parked', idle: 120 }] })
    });
    assert.equal(updates, 0);
    context.onMessageArrived({
        topic: 'custom/nested/detections/serial',
        payloadString: JSON.stringify({ list: [] })
    });
    assert.equal(updates, 0);
    context.onMessageArrived({
        topic: 'custom/nested/occupancy/serial/Parking',
        payloadString: JSON.stringify({ area: 'Parking', occupancy: { Car: 1 } })
    });
    assert.equal(updates, 1);
});

test('DataHub label filter renders without unsupported labels', () => {
    const source = fs.readFileSync(path.join(__dirname, '../app/ObjectDetection.c'), 'utf8');
    const inventory = source.match(/known_labels\[\]\s*=\s*\{([^}]+)\}/);
    assert.ok(inventory);
    const labels = Array.from(inventory[1].matchAll(/"([^"]+)"/g), match => match[1]);
    const element = {
        innerHTML: '',
        querySelectorAll() { return []; }
    };
    const context = {
        app: { settings: { scene: { ignoreClass: ['Animal', 'Trailer'] } } },
        document: { getElementById() { return element; } },
        window: {},
        console
    };
    vm.createContext(context);
    vm.runInContext(fs.readFileSync(path.join(__dirname, '../app/html/js/labelselector.js'), 'utf8'), context);
    vm.runInContext(section('function buildLabelSelector(', 'function renderLabelSelector('), context);
    context.buildLabelSelector(labels);
    const rendered = Array.from(element.innerHTML.matchAll(/for="class-([^"]+)"/g), match => match[1]);
    assert.deepEqual(rendered, [
        'Human', 'Head', 'Car', 'Truck', 'Bus', 'Bike', 'Vehicle',
        'LicensePlate', 'Bag', 'Unknown'
    ]);
});

test('label changes preserve excluded labels not present in the DataHub inventory', () => {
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

test('detection settings save confidence, idle time, COG and rotation', () => {
    let save, request;
    const values = {
        '#scene-confidence': '85', '#scene-maxIdle': '30',
        '#scene-cog': '2', '#scene-rotation': '90'
    };
    const $ = selector => ({
        click(callback) { save = callback; },
        val() { return values[selector]; }
    });
    $.ajax = options => { request = options; };
    const context = { $, app: { settings: { scene: { ignoreClass: ['Car'] } } }, showToast() {} };
    vm.createContext(context);
    vm.runInContext(section("$('#btn-save').click(", '/* ── Labels'), context);
    save();
    assert.deepEqual(JSON.parse(request.data).scene, {
        ignoreClass: ['Car'], confidence: 85, rotation: 90, cog: 2, maxIdle: 30
    });
});

test('video scales to its column and preserves the rotated aspect ratio', () => {
    let style;
    const context = {
        $: selector => ({
            css(value) { style = value; },
            append() {}
        }),
        location: { protocol: 'https:' },
        window: { location: { hostname: 'camera' }, addEventListener() {} },
        polyEditor: null
    };
    vm.createContext(context);
    vm.runInContext(section('function PlayVideo(', '/* ── Utilities'), context);
    context.PlayVideo('16:9', 90);
    assert.equal(style.width, '100%');
    assert.equal(style.maxWidth, '450px');
    assert.equal(style.aspectRatio, '450 / 800');
});
