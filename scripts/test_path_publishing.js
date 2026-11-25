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
