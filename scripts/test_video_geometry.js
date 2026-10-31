const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const test = require('node:test');

const root = path.resolve(__dirname, '../app/html');
const helper = fs.readFileSync(path.join(root, 'js/video-geometry.js'), 'utf8');

test('sizes sensor-aspect streams and overlays, preserving existing resolutions', () => {
    const context = vm.createContext({});
    vm.runInContext(helper, context);
    for (const [aspect, width, height, videoWidth, videoHeight] of [
        ['16:9', 800, 450, 1280, 720],
        ['4:3', 800, 600, 800, 600],
        ['1:1', 800, 800, 640, 640],
        ['16:10', 800, 500, 800, 500],
        ['2:1', 800, 400, 1280, 640],
        ['3:2', 800, 533, 1278, 852],
        ['1:2', 400, 800, 640, 1280],
        ['32:9', 800, 225, 1280, 360]
    ]) {
        for (const rotation of [0, 90, 180, 270]) {
            const geometry = context.getVideoGeometry(aspect, rotation);
            const swapped = rotation === 90 || rotation === 270;
            assert.equal(geometry.width, swapped ? height : width);
            assert.equal(geometry.height, swapped ? width : height);
            assert.equal(geometry.videoWidth, videoWidth);
            assert.equal(geometry.videoHeight, videoHeight);
            const [a, b] = aspect.split(':').map(Number);
            assert.equal(videoWidth * b, videoHeight * a);
        }
    }
    for (const invalid of ['', undefined, '0:9', '16:0', '-1:2', 'NaN:9', 'Infinity:1', '99999999999999999:1']) {
        assert.throws(() => context.getVideoGeometry(invalid), /Invalid camera aspect ratio/);
    }
});

test('all video pages request matching 2:1 streams and size their overlay containers', () => {
    for (const name of ['detections', 'advanced', 'occupancy', 'anomaly',
        'paths', '_paths', 'trackers', 'geospace']) {
        const html = fs.readFileSync(path.join(root, name + '.html'), 'utf8');
        assert.match(html, /<script src="js\/video-geometry.js"><\/script>/);
        const functionName = name === 'geospace' ? 'initializeVideo' : 'PlayVideo';
        const start = html.indexOf('function ' + functionName + '(');
        const end = html.indexOf('\n}', start) + 2;
        assert(start >= 0 && end > start);
        for (const rotation of [0, 90, 180, 270]) {
            const styles = {};
            let player = '';
            const context = vm.createContext({
                App: { settings: { scene: { rotation } } },
                AppState: { videoAspect: '2:1', map: null },
                location: { protocol: 'http:' },
                window: { location: { hostname: 'camera' }, addEventListener() {} },
                document: { getElementById: () => ({
                    set innerHTML(value) { player = value; }
                }) },
                $: selector => {
                    const element = {
                        css(key, value) {
                            if (selector === '#video-view') {
                                if (typeof key === 'object') Object.assign(styles, key);
                                else styles[key] = value;
                            }
                            return element;
                        },
                        attr() { return element; },
                        empty() { return element; },
                        append(value) { player = value; return element; },
                        0: { getContext() { return {}; } }
                    };
                    return element;
                }
            });
            vm.runInContext(helper + '\n' + html.slice(start, end), context);
            context[functionName]('2:1', rotation);
            const swapped = rotation === 90 || rotation === 270;
            assert.deepEqual(styles, {
                width: (swapped ? 400 : 800) + 'px',
                height: (swapped ? 800 : 400) + 'px'
            }, name);
            assert.match(player, /resolution="1280x640"/, name);
        }
    }
});
