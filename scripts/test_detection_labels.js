const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

const htmlRoot = path.join(__dirname, '../app/html');
const page = fs.readFileSync(path.join(htmlRoot, 'detections.html'), 'utf8');
const selector = fs.readFileSync(path.join(htmlRoot, 'js/labelselector.js'), 'utf8');
const objectDetection = fs.readFileSync(path.join(__dirname, '../app/ObjectDetection.c'), 'utf8');
const labels = [
    'Human', 'Head', 'Car', 'Truck', 'Bus', 'Bike', 'Vehicle', 'Other',
    'LicensePlate', 'Animal', 'Hat', 'Helmet', 'Bag', 'Trailer', 'Unknown'
];

function loadPage(ignoreClass = []) {
    const requests = [];
    const toasts = [];
    const element = {
        checkboxes: [],
        textContent: '',
        set innerHTML(html) {
            this.checkboxes = Array.from(html.matchAll(/<input [^>]+>/g), function ([input]) {
                return {
                    value: /value="([^"]+)"/.exec(input)[1],
                    checked: input.includes('checked'),
                    addEventListener(event, callback) { this[event] = callback; }
                };
            });
        },
        querySelectorAll() { return this.checkboxes; }
    };
    const jquery = () => ({ ready() {}, click() {} });
    jquery.ajax = request => requests.push(request);
    const context = vm.createContext({
        console,
        document: {
            getElementById: () => element,
            addEventListener() {}
        },
        $: jquery,
        setTimeout() { assert.fail('Static labels must not require retries'); }
    });
    context.window = context;
    vm.runInContext(selector, context);
    for (const [, script] of page.matchAll(/<script>([\s\S]*?)<\/script>/g)) {
        vm.runInContext(script, context);
    }
    context.initialApp = {
        settings: { scene: { ignoreClass, confidence: 50 } },
        status: { objectdetection: { connected: false }, detections: { labels } }
    };
    vm.runInContext('app = initialApp', context);
    context.showToast = (message, severity) => toasts.push({ message, severity });
    return { context, element, requests, toasts };
}

test('initializes the predefined label inventory before detector subscription', () => {
    const start = objectDetection.indexOf('int ObjectDetection_Init(');
    const end = objectDetection.indexOf('cJSON* ObjectDetection_Labels(', start);
    assert(start >= 0 && end > start);
    const initialization = objectDetection.slice(start, end);
    const labelsIndex = initialization.indexOf('initialize_detection_labels();');
    const subscriptionIndex = initialization.indexOf('if (VOD_Init(');
    assert(labelsIndex >= 0 && labelsIndex < subscriptionIndex);
});

test('renders all predefined labels immediately with a disconnected detector', () => {
    const { context, element, requests } = loadPage(['Bike', 'Head']);
    vm.runInContext('renderLabelSelector(app.status.detections.labels)', context);
    assert.deepEqual(element.checkboxes.map(box => box.value), labels);
    assert.deepEqual(element.checkboxes.filter(box => !box.checked).map(box => box.value),
        ['Head', 'Bike']);
    assert.equal(requests.length, 0);
});

test('saves label changes while preserving unlisted exclusions and scene settings', () => {
    const { context, element, requests, toasts } = loadPage(['LegacyClass', 'Bike']);
    vm.runInContext('renderLabelSelector(app.status.detections.labels)', context);
    const human = element.checkboxes.find(box => box.value === 'Human');
    human.checked = false;
    human.change({});
    assert.equal(requests.length, 1);
    assert.equal(requests[0].type, 'POST');
    assert.equal(requests[0].url, 'settings');
    assert.deepEqual(JSON.parse(requests[0].data), {
        scene: { ignoreClass: ['LegacyClass', 'Human', 'Bike'], confidence: 50 }
    });
    requests[0].success();
    requests[0].error();
    assert.deepEqual(toasts.map(toast => toast.severity), ['info', 'danger']);

    const bike = element.checkboxes.find(box => box.value === 'Bike');
    bike.checked = true;
    bike.change({});
    assert.deepEqual(JSON.parse(requests[1].data).scene.ignoreClass, ['LegacyClass', 'Human']);
});

test('reports a missing static inventory explicitly without polling DataHub', () => {
    for (const inventory of [undefined, null, [], {}]) {
        const { context, element, requests, toasts } = loadPage();
        context.inventory = inventory;
        vm.runInContext('renderLabelSelector(inventory)', context);
        assert.equal(element.textContent, 'Could not load the predefined label list.');
        assert.equal(requests.length, 0);
        assert.equal(toasts[0].severity, 'danger');
    }
});
