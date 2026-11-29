const assert = require('node:assert/strict');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const { execFileSync } = require('node:child_process');
const test = require('node:test');

test('completed paths require three points and at least 150 units of net displacement', () => {
    const app = path.resolve(__dirname, '../app');
    const source = fs.readFileSync(path.join(app, 'main.c'), 'utf8');
    const first = source.indexOf('void Publish_Path(');
    const last = source.indexOf('/* ── Occupancy helpers', first);
    assert(first >= 0 && last > first);
    const harness = `
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "cJSON.h"
#define LOG_WARN(...) fprintf(stderr, __VA_ARGS__)
static int publishPath = 1, published;
static cJSON *recent;
static double input_distance = 12.4;
static const char *ACAP_DEVICE_Prop(const char *name) { (void)name; return "serial"; }
static cJSON *ACAP_STATUS_Object(const char *group, const char *name) {
    assert(strcmp(group, "detections") == 0 && strcmp(name, "paths") == 0);
    return recent;
}
static void Main_Publish_JSON(const char *topic, cJSON *payload, int qos, int retained, int enabled) {
    (void)qos; (void)retained; (void)enabled;
    assert(strcmp(topic, "path/serial") == 0);
    cJSON *distance = cJSON_GetObjectItem(payload, "distance");
    assert(cJSON_IsNumber(distance));
    assert(distance->valuedouble == floor(input_distance + 0.5));
    char *serialized = cJSON_PrintUnformatted(distance);
    char expected[32];
    snprintf(expected, sizeof(expected), "%.0f", floor(input_distance + 0.5));
    assert(serialized && strcmp(serialized, expected) == 0);
    free(serialized);
    cJSON *point = NULL;
    cJSON_ArrayForEach(point, cJSON_GetObjectItem(payload, "path"))
        assert(!cJSON_GetObjectItem(point, "t"));
    published++;
}
${source.slice(first, last)}
static void check(int length, double dx, double dy, int expected) {
    int before = published;
    int recent_before = cJSON_GetArraySize(recent);
    cJSON *payload = cJSON_CreateObject();
    cJSON_AddNumberToObject(payload, "dx", dx);
    cJSON_AddNumberToObject(payload, "dy", dy);
    cJSON_AddNumberToObject(payload, "distance", input_distance);
    cJSON *points = cJSON_AddArrayToObject(payload, "path");
    for (int i = 0; i < length; i++) {
        cJSON *point = cJSON_CreateObject();
        cJSON_AddNumberToObject(point, "t", i);
        cJSON_AddItemToArray(points, point);
    }
    Publish_Path(payload);
    assert(published == before + expected);
    assert(cJSON_GetArraySize(recent) == recent_before + expected);
}
int main(void) {
    recent = cJSON_CreateArray();
    check(2, 500, 500, 0);
    check(3, 0, 0, 0);
    check(4, 149.9, 0, 0);
    check(3, 90, 119.9, 0);
    check(3, 150, 0, 1);
    check(3, 0, -150, 1);
    check(3, -90, -120, 1);
    check(3, 110, 110, 1);
    check(3, 150.1, 0, 1);
    publishPath = 0;
    check(3, 149, 0, 0);
    check(3, 151, 0, 1);
    input_distance = 12.5;
    check(3, 151, 0, 1);
    input_distance = 12.6;
    check(3, 151, 0, 1);
    input_distance = 12;
    check(3, 151, 0, 1);
    cJSON *invalid = cJSON_Parse("{\\"dx\\":\\"150\\",\\"dy\\":0,\\"path\\":[{},{},{}]}");
    int before = published;
    Publish_Path(invalid);
    assert(published == before);
    cJSON_Delete(recent);
    return 0;
}
`;
    const directory = fs.mkdtempSync(path.join(os.tmpdir(), 'dataq-path-test-'));
    try {
        const input = path.join(directory, 'paths.c');
        const executable = path.join(directory, 'paths');
        fs.writeFileSync(input, harness);
        execFileSync('cc', ['-std=gnu11', '-Wall', '-Wextra', '-Werror', '-I', app,
            input, path.join(app, 'cJSON.c'), '-lm', '-o', executable]);
        execFileSync(executable);
    } finally {
        fs.rmSync(directory, { recursive: true, force: true });
    }
});

test('completed paths retain tracker birth and final positions', () => {
    const app = path.resolve(__dirname, '../app');
    const source = fs.readFileSync(path.join(app, 'main.c'), 'utf8');
    const first = source.indexOf('cJSON* ProcessPaths(');
    const last = source.indexOf('static guint anomaly_timeout_id', first);
    assert(first >= 0 && last > first);
    const harness = `
#include <assert.h>
#include <math.h>
#include <stdlib.h>
#include "cJSON.h"
static cJSON *PathCache;
static int GeoSpace_transform(int x, int y, double *lat, double *lon) {
    (void)x; (void)y; (void)lat; (void)lon; return 0;
}
${source.slice(first, last)}
static cJSON *tracker(int x, int active, double age, int distance, int timestamp) {
    cJSON *obj = cJSON_CreateObject();
    cJSON_AddStringToObject(obj, "id", "1");
    cJSON_AddStringToObject(obj, "class", "Human");
    cJSON_AddBoolToObject(obj, "active", active);
    cJSON_AddNumberToObject(obj, "confidence", 80);
    cJSON_AddNumberToObject(obj, "age", age);
    cJSON_AddNumberToObject(obj, "distance", distance);
    cJSON_AddNumberToObject(obj, "bx", 20);
    cJSON_AddNumberToObject(obj, "by", 150);
    cJSON_AddNumberToObject(obj, "cx", x);
    cJSON_AddNumberToObject(obj, "cy", 150);
    cJSON_AddNumberToObject(obj, "dx", x - 20);
    cJSON_AddNumberToObject(obj, "dy", 0);
    cJSON_AddNumberToObject(obj, "birth", 1000);
    cJSON_AddNumberToObject(obj, "timestamp", timestamp);
    cJSON_AddNumberToObject(obj, "previousTimestamp", timestamp - 1000);
    return obj;
}
static cJSON *send(int x, int active, double age, int distance, int timestamp) {
    cJSON *obj = tracker(x, active, age, distance, timestamp);
    cJSON *result = ProcessPaths(obj);
    cJSON_Delete(obj);
    return result;
}
int main(void) {
    assert(send(20, 1, 0, 0, 1000) == NULL);
    assert(cJSON_GetObjectItem(PathCache, "1"));
    assert(cJSON_GetArraySize(cJSON_GetObjectItem(cJSON_GetObjectItem(PathCache, "1"), "path")) == 1);
    assert(send(300, 1, 2, 28, 3000) == NULL);
    assert(send(960, 1, 3, 94, 4000) == NULL);
    cJSON *path = send(990, 0, 4, 97, 5000);
    assert(path);
    cJSON *points = cJSON_GetObjectItem(path, "path");
    cJSON *first = cJSON_GetArrayItem(points, 0);
    cJSON *last = cJSON_GetArrayItem(points, cJSON_GetArraySize(points) - 1);
    assert(cJSON_GetObjectItem(first, "x")->valueint == 20);
    assert(cJSON_GetObjectItem(last, "x")->valueint == 990);
    assert(cJSON_GetArraySize(points) == 4);
    assert(cJSON_GetObjectItem(path, "dx")->valueint == 970);
    cJSON_Delete(path);
    assert(send(20, 1, 0, 0, 1000) == NULL);
    assert(send(300, 1, 2, 28, 3000) == NULL);
    path = send(300, 0, 3, 28, 4000);
    assert(path);
    points = cJSON_GetObjectItem(path, "path");
    assert(cJSON_GetArraySize(points) == 2);
    cJSON_Delete(path);
    cJSON_Delete(PathCache);
    return 0;
}
`;
    const directory = fs.mkdtempSync(path.join(os.tmpdir(), 'dataq-path-endpoints-'));
    try {
        const input = path.join(directory, 'paths.c');
        const executable = path.join(directory, 'paths');
        fs.writeFileSync(input, harness);
        execFileSync('cc', ['-std=gnu11', '-Wall', '-Wextra', '-Werror', '-I', app,
            input, path.join(app, 'cJSON.c'), '-lm', '-o', executable]);
        execFileSync(executable);
    } finally {
        fs.rmSync(directory, { recursive: true, force: true });
    }
});
