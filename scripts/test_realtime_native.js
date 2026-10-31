const assert = require('node:assert/strict');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const http = require('node:http');
const { execFileSync, spawn } = require('node:child_process');
const { once } = require('node:events');

const civetweb = process.env.CIVETWEB_SOURCE;
if (!civetweb) throw new Error('Set CIVETWEB_SOURCE to the CivetWeb v1.16 source directory');
const directory = fs.mkdtempSync(path.join(os.tmpdir(), 'dataq-sse-test-'));
const binary = path.join(directory, 'test');
execFileSync('cc', [
    '-DNO_SSL', '-I', path.join(civetweb, 'include'),
    path.join(__dirname, 'test_realtime_native.c'),
    path.join(__dirname, '../app/cJSON.c'), path.join(civetweb, 'src/civetweb.c'),
    '-pthread', '-ldl', '-lm', '-o', binary
]);
const child = spawn(binary, [], { stdio: ['pipe', 'pipe', 'inherit'] });
const requests = [];
const deadline = setTimeout(() => child.kill(), 30000);

function request(feed, headers = {}, method = 'GET') {
    return new Promise((resolve, reject) => {
        const req = http.request({
            host: '127.0.0.1', port: 39081,
            path: '/local/dataq/realtime/' + feed, method,
            headers: { Host: 'camera.internal', Origin: 'http://camera.internal',
                Accept: 'text/event-stream', ...headers }
        }, response => {
            response.text = '';
            response.on('data', chunk => { response.text += chunk.toString(); });
            resolve(response);
        });
        requests.push(req);
        req.on('error', reject);
        req.end();
    });
}

async function until(predicate) {
    const limit = Date.now() + 15000;
    while (!predicate()) {
        if (Date.now() > limit) throw new Error('Timed out waiting for SSE data');
        await new Promise(resolve => setTimeout(resolve, 20));
    }
}

(async () => {
    try {
        await Promise.race([
            once(child.stdout, 'data'),
            once(child, 'exit').then(([code]) => { throw new Error(`Startup failed: ${code}`); })
        ]);
        for (const [feed, headers, method, status] of [
            ['unknown', {}, 'GET', 404],
            ['detections', {}, 'POST', 403],
            ['detections?topic=other', {}, 'GET', 403],
            ['detections', { Origin: 'http://other.internal' }, 'GET', 403],
            ['detections', { Accept: '*/*' }, 'GET', 403]
        ]) assert.equal((await request(feed, headers, method)).statusCode, status);
        const feeds = {
            detections: ['detections'], paths: ['path'], trackers: ['tracker'],
            occupancy: ['detections', 'occupancy'], geospace: ['tracker', 'geospace'],
            events: ['event']
        };
        const streams = {};
        for (const feed of Object.keys(feeds)) {
            streams[feed] = await request(feed);
            assert.equal(streams[feed].statusCode, 200);
            assert.equal(streams[feed].headers['content-type'], 'text/event-stream');
        }
        child.stdin.write('publish\n');
        for (const [feed, types] of Object.entries(feeds)) {
            const stream = streams[feed];
            await until(() => stream.text.split('\n').filter(line => line.startsWith('data: ')).length === types.length);
            const events = stream.text.split('\n').filter(line => line.startsWith('data: '))
                .map(line => JSON.parse(line.slice(6)));
            assert.deepEqual(events.map(event => event.topic.split('/')[2]), types);
            for (const event of events)
                assert.equal(event.payload, '{\n"value":"original\\ntext"\r\n}');
        }
        await until(() => streams.events.text.includes(': heartbeat'));
        for (let i = 6; i < 16; i++)
            assert.equal((await request('detections')).statusCode, 200);
        assert.equal((await request('detections')).statusCode, 503);
        console.log('PASS: real SSE startup, per-page feed isolation, exact payloads, heartbeat, read-only restrictions and client limit');
    } finally {
        const exit = once(child, 'exit');
        child.stdin.end('stop\n');
        await exit;
        clearTimeout(deadline);
        for (const req of requests) req.destroy();
        fs.rmSync(directory, { recursive: true, force: true });
    }
})().catch(error => {
    console.error(error);
    process.exitCode = 1;
});
