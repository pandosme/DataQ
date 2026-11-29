const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const os = require('node:os');
const { execFileSync } = require('node:child_process');
const test = require('node:test');

const root = path.resolve(__dirname, '..');
const frame = 'com.axis.scene.frame.v1';
const experimental = 'com.axis.scene.frame.experimental.static.v0';
const sceneFrame = 'com.axis.scene.frame.experimental.v0';
const html = fs.readFileSync(path.join(root, 'app/html/advanced.html'), 'utf8');

function load(scene) {
    const requests = [];
    const toasts = [];
    const select = {
        value: '',
        options: [{ value: sceneFrame }, { value: frame }, { value: experimental }],
        appendChild(option) { this.options.push(option); }
    };
    const status = { textContent: '' };
    const context = vm.createContext({
        document: {
            getElementById: id => id === 'datahub-topic' ? select : status,
            createElement: () => ({})
        },
        $: { ajax: request => requests.push(request) },
        appData: { settings: { scene } },
        showToast: (text, severity) => toasts.push({ text, severity })
    });
    const start = html.indexOf('function loadDataHubTopic()');
    const end = html.indexOf('function saveSceneSettings()', start);
    assert(start >= 0 && end > start);
    vm.runInContext(html.slice(start, end), context);
    return { context, requests, toasts, select, status };
}

test('GUI contains the supported frame choices', () => {
    const select = html.match(/<select[^>]*id="datahub-topic"[^>]*>([\s\S]*?)<\/select>/);
    assert.ok(select);
    assert.deepEqual([...select[1].matchAll(/<option value="([^"]+)"/g)].map(match => match[1]),
        [sceneFrame, frame, experimental]);
});

test('native definition lookup queries only subscribed topics without inventory scans', () => {
    const source = fs.readFileSync(path.join(root, 'app/VOD_DDH.c'), 'utf8');
    assert.doesNotMatch(source, /dh_client_get_topic_list|dh_client_get_topic_instances/);
    const start = source.indexOf('static bool load_subscribed_topic_definitions(');
    const end = source.indexOf('static double clamp_unit(', start);
    assert(start >= 0 && end > start);
    const directory = fs.mkdtempSync(path.join(os.tmpdir(), 'dataq-topic-lookup-test-'));
    try {
        const input = path.join(directory, 'test.c');
        const binary = path.join(directory, 'test');
        fs.writeFileSync(input, `
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#define LOG_WARN(...) ((void)0)
#define DDH_TOPIC "com.axis.scene.object_track.v1"
typedef int DHError;
typedef int DHTopic;
static void *ddh_client;
static const char *selected;
static int lookups, cached, destroyed, errors, fail_lookup, fail_definition;
static DHTopic topic;
static const char *active_frame_topic(void) { return selected; }
static DHTopic *dh_client_get_topic(void *client, const char *name, DHError **error) {
    (void)client; (void)error;
    assert(strcmp(name, lookups++ == 0 ? selected : DDH_TOPIC) == 0);
    return fail_lookup ? NULL : &topic;
}
static const char *dh_topic_get_json_definition(DHTopic *value, DHError **error) {
    (void)error; assert(value == &topic); return fail_definition ? NULL : "{}";
}
static void cache_topic_definition(const char *name, const char *json) {
    assert(strcmp(name, cached++ == 0 ? selected : DDH_TOPIC) == 0);
    assert(strcmp(json, "{}") == 0);
}
static void dh_topic_destroy(DHTopic *value) { assert(value == &topic); destroyed++; }
static void log_ddh_error(DHError **error, const char *context) {
    (void)error; (void)context; errors++;
}
${source.slice(start, end)}
int main(void) {
    const char *choices[] = {"${frame}", "${experimental}", "${sceneFrame}"};
    for (size_t i = 0; i < 3; i++) {
        selected = choices[i]; lookups = cached = destroyed = 0;
        assert(load_subscribed_topic_definitions());
        assert(lookups == 2 && cached == 2 && destroyed == 2 && errors == 0);
    }
    fail_lookup = 1; lookups = cached = destroyed = 0;
    assert(!load_subscribed_topic_definitions());
    assert(lookups == 2 && cached == 0 && destroyed == 0 && errors == 2);
    fail_lookup = 0; fail_definition = 1; lookups = errors = 0;
    assert(load_subscribed_topic_definitions());
    assert(lookups == 2 && cached == 0 && destroyed == 2 && errors == 2);
    return 0;
}
`);
        execFileSync('cc', ['-std=c99', '-Wall', '-Wextra', '-Werror', input, '-o', binary]);
        execFileSync(binary);
    } finally {
        fs.rmSync(directory, { recursive: true, force: true });
    }
});

test('loads explicit source and migrates legacy experimental selection', () => {
    for (const [scene, expected] of [
        [{}, experimental],
        [{ staticObjectsExperimental: true }, experimental],
        [{ dataHubTopic: frame, staticObjectsExperimental: true }, frame],
        [{ dataHubTopic: experimental }, experimental]
    ]) {
        const { context, select, requests, status } = load(scene);
        context.loadDataHubTopic();
        assert.equal(select.value, expected);
        assert.equal(requests[0].type, 'GET');
        requests[0].success({ source: {
            topic: frame, connected: true, classification_status: 'unclassified-only'
        } });
        assert.match(status.textContent, /Active: com.axis.scene.frame.v1.*unclassified-only/);
        requests[0].error();
        assert.match(status.textContent, /Could not read/);
    }
});

test('persists each supported topic, keeps scene settings, and reports restart after success', () => {
    for (const topic of [frame, experimental, sceneFrame]) {
        const { context, select, requests, toasts } = load({ confidence: 30, ignoreClass: ['Head'] });
        select.value = topic;
        context.saveDataHubTopic();
        assert.equal(requests[0].type, 'POST');
        assert.equal(requests[0].url, 'settings');
        const scene = JSON.parse(requests[0].data).scene;
        assert.deepEqual(scene, {
            confidence: 30, ignoreClass: ['Head'],
            dataHubTopic: topic, staticObjectsExperimental: topic === experimental
        });
        assert.equal(context.appData.settings.scene.dataHubTopic, undefined);
        requests[0].error();
        assert.equal(context.appData.settings.scene.dataHubTopic, undefined);
        assert.equal(toasts[0].severity, 'danger');
        requests[0].success();
        assert.equal(context.appData.settings.scene.dataHubTopic, topic);
        assert.match(toasts[1].text, /Restart DataQ/);
        const reloaded = load(scene);
        reloaded.context.loadDataHubTopic();
        assert.equal(reloaded.select.value, topic);
    }
});

test('does not silently replace an unsupported saved topic or submit it', () => {
    const { context, requests, select, toasts } = load({ dataHubTopic: frame + '#1' });
    context.loadDataHubTopic();
    assert.equal(select.value, frame + '#1');
    assert.equal(toasts[0].severity, 'danger');
    requests.length = 0;
    context.saveDataHubTopic();
    assert.equal(requests.length, 0);
    assert.equal(toasts[1].severity, 'danger');
});

test('native adapter selects the topic and rejects unsupported names and live changes', () => {
    const source = fs.readFileSync(path.join(root, 'app/VOD_DDH.c'), 'utf8');
    const start = source.indexOf('bool VOD_Set_Topic(');
    const end = source.indexOf('bool VOD_Static_Object_Mode(', start);
    assert(start >= 0 && end > start);
    const directory = fs.mkdtempSync(path.join(os.tmpdir(), 'dataq-topic-test-'));
    try {
        const input = path.join(directory, 'test.c');
        const binary = path.join(directory, 'test');
        fs.writeFileSync(input, `
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#define LOG_WARN(...) ((void)0)
#define DDH_FRAME_TOPIC "${frame}"
#define DDH_STATIC_FRAME_TOPIC "${experimental}"
#define DDH_EXPERIMENTAL_FRAME_TOPIC "${sceneFrame}"
static void *ddh_client;
static bool static_object_mode;
static const char *selected_frame_topic;
${source.slice(start, end)}
int main(void) {
    assert(VOD_Set_Topic(DDH_FRAME_TOPIC) && !static_object_mode);
    assert(VOD_Set_Topic(DDH_STATIC_FRAME_TOPIC) && static_object_mode);
    assert(VOD_Set_Topic(DDH_EXPERIMENTAL_FRAME_TOPIC) && static_object_mode);
    assert(strcmp(selected_frame_topic, DDH_EXPERIMENTAL_FRAME_TOPIC) == 0);
    assert(!VOD_Set_Topic(NULL) && static_object_mode);
    assert(!VOD_Set_Topic("com.axis.analytics_scene_description") && static_object_mode);
    assert(!VOD_Set_Topic("com.axis.scene.frame.v1#1") && static_object_mode);
    ddh_client = &static_object_mode;
    assert(!VOD_Set_Topic(DDH_FRAME_TOPIC) && static_object_mode);
    return 0;
}
`);
        execFileSync('cc', ['-std=c99', '-Wall', '-Wextra', '-Werror', input, '-o', binary]);
        execFileSync(binary);
    } finally {
        fs.rmSync(directory, { recursive: true, force: true });
    }
});

test('restores the selected source through the native settings merge after restart', () => {
    const source = fs.readFileSync(path.join(root, 'app/ACAP.c'), 'utf8');
    const start = source.indexOf('    cJSON* savedSettings = ACAP_FILE_Read("localdata/settings.json");');
    const end = source.indexOf('    cJSON_AddItemToObject(app, "settings", settings);', start);
    assert(start >= 0 && end > start);
    const defaults = fs.readFileSync(path.join(root, 'app/settings/settings.json'), 'utf8');
    const directory = fs.mkdtempSync(path.join(os.tmpdir(), 'dataq-source-restart-'));
    try {
        const input = path.join(directory, 'test.c');
        const executable = path.join(directory, 'test');
        fs.writeFileSync(input, `
#include <assert.h>
#include <string.h>
#include "cJSON.h"
static cJSON *saved;
static cJSON *ACAP_FILE_Read(const char *path) {
    assert(strcmp(path, "localdata/settings.json") == 0);
    return cJSON_Duplicate(saved, 1);
}
int main(void) {
    cJSON *settings = cJSON_Parse(${JSON.stringify(defaults)});
    assert(settings);
    saved = cJSON_CreateObject();
    cJSON *scene = cJSON_AddObjectToObject(saved, "scene");
    cJSON_AddStringToObject(scene, "dataHubTopic", "${frame}");
    cJSON_AddNumberToObject(scene, "confidence", 70);
${source.slice(start, end)}
    scene = cJSON_GetObjectItem(settings, "scene");
    assert(strcmp(cJSON_GetObjectItem(scene, "dataHubTopic")->valuestring, "${frame}") == 0);
    assert(cJSON_GetObjectItem(scene, "confidence")->valueint == 70);
    cJSON_Delete(saved);
    cJSON_Delete(settings);
    return 0;
}
`);
        execFileSync('cc', ['-std=c99', '-Wall', '-Wextra', '-Werror',
            '-I', path.join(root, 'app'), input, path.join(root, 'app/cJSON.c'),
            '-lm', '-o', executable]);
        execFileSync(executable);
    } finally {
        fs.rmSync(directory, { recursive: true, force: true });
    }
});
