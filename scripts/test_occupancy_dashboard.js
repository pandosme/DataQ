const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

test('graph spans local midnight to midnight and leaves future hours blank', () => {
    const source = fs.readFileSync(path.join(__dirname, '../app/html/js/occupancy-history.js'), 'utf8');
    const start = source.indexOf('    function drawChart(');
    const end = source.indexOf('    async function refresh()', start);
    const html = fs.readFileSync(path.join(__dirname, '../app/html/occupancy.html'), 'utf8');
    assert(html.indexOf('id="history-chart"') > html.indexOf('id="area-list"'));

    for (const date of ['2026-11-24T12:00:00', '2026-03-29T12:00:00', '2026-10-25T12:00:00']) {
        const now = new Date(date).getTime();
        const midnight = new Date(now);
        midnight.setHours(0, 0, 0, 0);
        const tomorrow = new Date(midnight);
        tomorrow.setDate(tomorrow.getDate() + 1);
        const span = tomorrow - midnight;
        const paths = [];
        const text = [];
        const context = {
            canvas: { width: 1000, height: 280, getContext: () => ({
                clearRect() {}, beginPath() {}, stroke() {},
                moveTo(x, y) { paths.push(['move', x, y]); },
                lineTo(x, y) { paths.push(['line', x, y]); },
                fillText(value, x, y) { text.push({ value, x, y }); }
            }) },
            legend: { replaceChildren() {}, appendChild() {} },
            document: { createElement: () => ({ style: {} }) },
            colors: ['blue'], Date
        };
        vm.createContext(context);
        vm.runInContext(source.slice(start, end), context);
        context.drawChart([
            { timestamp: midnight.getTime() - 1000, occupancy: { Car: 2 } },
            { timestamp: now - 1000, occupancy: { Car: 3 } },
            { timestamp: now + 1000, occupancy: { Car: 100 } }
        ], now);
        const ticks = text.filter(item => item.y === 268);
        assert.deepEqual(ticks.map(item => item.value), ['00:00', '06:00', '12:00', '18:00', '00:00']);
        assert.equal(ticks[0].x, 56);
        assert.equal(ticks[4].x, 944);
        const noonX = 56 + 888 * (now - midnight.getTime()) / span;
        assert.equal(ticks[2].x, noonX);
        assert.equal(paths[paths.length - 1][1], noonX);
        assert.equal(paths[10][1], 56);
        assert(text.some(item => item.value === '3.0'));
    }
});

test('dashboard renders reported history, area selection, updates and failures', async () => {
    class Element {
        constructor() { this.children = []; this.textContent = ''; this.style = {}; this.value = ''; this.events = {}; }
        replaceChildren() { this.children = []; this.textContent = ''; this.value = ''; }
        appendChild(child) {
            this.children.push(child);
            if (this === elements['history-area'] && this.children.length === 1) this.value = child.value;
        }
        addEventListener(name, callback) { this.events[name] = callback; }
    }
    const elements = {};
    for (const id of ['history-area', 'history-latest', 'history-updated', 'history-notice', 'history-legend', 'history-chart'])
        elements[id] = new Element();
    const paths = [];
    elements['history-chart'].width = 1000;
    elements['history-chart'].height = 280;
    elements['history-chart'].getContext = () => ({
        clearRect() {}, beginPath() {}, moveTo(x, y) { paths.push(['move', x, y]); },
        lineTo(x, y) { paths.push(['line', x, y]); }, stroke() {}, fillText() {}
    });
    const now = Date.now();
    let response = {
        started: now - 1000, truncated: false,
        history: [
            { timestamp: now - 800, occupancy: { Car: 1 } },
            { timestamp: now - 700, occupancy: { Car: 2 } },
            { area: 'Parking', timestamp: now - 600, occupancy: { Car: 3.5 } }
        ],
        latest: [
            { timestamp: now - 700, occupancy: { Car: 2 } },
            { area: 'Parking', timestamp: now - 600, occupancy: { Car: 3.5 } }
        ]
    };
    const scheduled = [];
    const context = {
        document: { getElementById: id => elements[id], createElement: () => new Element() },
        window: { addEventListener() {} }, console: { error() {} },
        fetch: async () => response instanceof Error
            ? Promise.reject(response)
            : { ok: true, json: async () => response },
        setInterval: () => 1, clearInterval() {},
        setTimeout: fn => { scheduled.push(fn); return scheduled.length; }, clearTimeout() {}
    };
    vm.createContext(context);
    vm.runInContext(fs.readFileSync(path.join(__dirname, '../app/html/js/occupancy-history.js'), 'utf8'), context);
    const dashboard = context.createOccupancyDashboard(() => []);
    await new Promise(resolve => setImmediate(resolve));
    assert.equal(elements['history-latest'].children[0].textContent, 'Car: 2');
    assert.equal(elements['history-area'].children.length, 2);
    assert(paths.some(path => path[0] === 'line'));

    elements['history-area'].value = 'Parking';
    elements['history-area'].events.change();
    assert.equal(elements['history-latest'].children[0].textContent, 'Car: 3.5');
    response = { ...response, truncated: true,
        latest: [{ area: 'Parking', timestamp: now, occupancy: { Car: 4 } }] };
    dashboard.schedule();
    scheduled.shift()();
    await new Promise(resolve => setImmediate(resolve));
    assert.equal(elements['history-latest'].children[0].textContent, 'Car: 4');
    assert.match(elements['history-notice'].textContent, /less than 24 hours/);

    response = new Error('offline');
    dashboard.schedule();
    scheduled.shift()();
    await new Promise(resolve => setImmediate(resolve));
    assert.match(elements['history-notice'].textContent, /out of date/);
});
