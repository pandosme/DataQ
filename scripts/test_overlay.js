const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

const html = fs.readFileSync(path.join(__dirname, '../app/html/detections.html'), 'utf8');
const videoLayout = fs.readFileSync(path.join(__dirname, '../app/html/js/video-layout.js'), 'utf8');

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
    vm.runInContext(videoLayout, context);
    vm.runInContext(section('function PlayVideo(', '/* ── Utilities'), context);
    context.PlayVideo({ videoResolution: { width: 1280, height: 720 } }, 90);
    assert.equal(style.width, '100%');
    assert.equal(style.maxWidth, '450px');
    assert.equal(style.aspectRatio, '450 / 800');
});

test('live views use the selected camera resolution and align their overlay containers', () => {
    const pages = [
        'detections.html', 'occupancy.html', 'advanced.html', 'anomaly.html',
        'paths.html', '_paths.html', 'trackers.html', 'geospace.html'
    ];
    for (const page of pages) {
        const source = fs.readFileSync(path.join(__dirname, '../app/html', page), 'utf8');
        const name = page === 'geospace.html' ? 'initializeVideo' : 'PlayVideo';
        const start = source.indexOf(`function ${name}(`);
        const end = source.indexOf('\n}', start);
        assert(start >= 0 && end > start, page);

        assert.match(source, /src="js\/video-layout\.js"/, page);
        for (const [vw, vh, rotation, width, height] of [
            [1280, 640, 0, 800, 400],
            [1280, 640, 90, 400, 800],
            [1280, 720, 0, 800, 450],
            [1600, 1280, 0, 800, 640],
            [1920, 640, 270, 267, 800]
        ]) {
            const device = { videoResolution: { width: vw, height: vh } };
            const styles = {};
            let player = '';
            const canvas = { getContext() { return {}; } };
            const $ = selector => {
                const element = {
                    0: canvas,
                    css(key, value) {
                        styles[selector] ||= {};
                        if (typeof key === 'object') Object.assign(styles[selector], key);
                        else styles[selector][key] = value;
                        return element;
                    },
                    attr() { return element; },
                    empty() { return element; },
                    append(value) { player = value; return element; }
                };
                return element;
            };
            const video = { set innerHTML(value) { player = value; } };
            const context = {
                $, location: { protocol: 'http:' },
                window: { location: { hostname: 'camera' }, addEventListener() {} },
                document: { getElementById() { return video; } },
                App: { device, settings: { scene: { rotation } } },
                AppState: { map: null },
                polyEditor: null
            };
            vm.createContext(context);
            vm.runInContext(videoLayout, context);
            vm.runInContext(source.slice(start, end + 2), context);
            context[name](device, rotation);
            assert.match(player, new RegExp(`resolution="${vw}x${vh}"`), page);
            const view = styles['#video-view'];
            if (view.aspectRatio) {
                assert.equal(view.aspectRatio, `${width} / ${height}`, page);
                assert.equal(view.maxWidth, `${width}px`, page);
            } else {
                assert.equal(view.width, `${width}px`, page);
                assert.equal(view.height, `${height}px`, page);
            }
        }
    }
});

test('missing native video resolution is reported instead of displaying a cropped stream', () => {
    let message;
    const context = {
        console: { error() {} },
        showToast(text) { message = text; }
    };
    vm.createContext(context);
    vm.runInContext(videoLayout, context);
    assert.equal(context.getVideoLayout({}, 0), null);
    assert.match(message, /video resolution/i);
});
