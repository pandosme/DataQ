const assert = require('node:assert/strict');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const { execFileSync } = require('node:child_process');
const test = require('node:test');

test('occupancy respects motion in on-change and periodic modes', () => {
    const app = path.resolve(__dirname, '../app');
    const source = fs.readFileSync(path.join(app, 'main.c'), 'utf8').replace(/\r\n/g, '\n');
    function section(start, end) {
        const first = source.indexOf(start);
        const last = source.indexOf(end, first);
        assert(first >= 0 && last > first);
        return source.slice(first, last);
    }

    const harness = `
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "cJSON.h"
typedef int gboolean;
typedef unsigned int guint;
typedef void *gpointer;
#define G_SOURCE_CONTINUE 1
#define LOG_WARN(...) fprintf(stderr, __VA_ARGS__)
#define MAX_AREAS 8
#define MAX_POLY_VERTICES 32
${section('typedef struct {\n    int    id;', 'static void Main_Publish_JSON')}
static cJSON *settings, *published, *published_payload, *status_counter, *recorded;
static double now;
static int publishOccupancy = 1, publish_count;
static cJSON *ACAP_Get_Config(const char *name) { (void)name; return settings; }
static double ACAP_DEVICE_Timestamp(void) { return now; }
static const char *ACAP_DEVICE_Prop(const char *name) { (void)name; return "serial"; }
static cJSON *ObjectDetection_Labels(void) { return cJSON_Parse("[\\"Car\\"]"); }
static void ACAP_STATUS_SetObject(const char *group, const char *name, cJSON *data) {
    (void)group; (void)name;
    cJSON_Delete(status_counter);
    cJSON *counter = cJSON_GetObjectItem(data, "counter");
    status_counter = cJSON_Duplicate(counter ? counter : data, 1);
}
static void Main_Publish_JSON(const char *topic, cJSON *payload, int qos, int retained, int enabled) {
    (void)topic; (void)qos; (void)retained; (void)enabled;
    cJSON_Delete(published);
    published = cJSON_Duplicate(cJSON_GetObjectItem(payload, "occupancy"), 1);
    cJSON_Delete(published_payload);
    published_payload = cJSON_Duplicate(payload, 1);
    publish_count++;
}
static void OccupancyHistory_Record(const cJSON *payload) {
    cJSON_Delete(recorded);
    recorded = cJSON_Duplicate(payload, 1);
}
${section('static int point_in_polygon(', '/* Forward declaration')}
static void publish_occupancy(const char *area_name, cJSON *counter, double now);
${section('static gboolean periodic_occupancy_cb(', '/*\n * Load / reload area')}
${section('static void publish_occupancy(const char* area_name, cJSON* counter, double now) {', 'int lasty_detections_was_empty')}
static double car_count(cJSON *counter) {
    cJSON *car = cJSON_GetObjectItem(counter, "Car");
    return car ? car->valuedouble : 0;
}
static void check_report(int moving, int stationary, const char *expected_count,
                         int periodic_minutes, const char *area) {
    cJSON *occ = cJSON_GetObjectItem(settings, "occupancy");
    cJSON_ReplaceItemInObject(occ, "moving", cJSON_CreateBool(moving));
    cJSON_ReplaceItemInObject(occ, "stationary", cJSON_CreateBool(stationary));
    g_occ_periodic = periodic_minutes > 0;
    g_occ_interval_sec = periodic_minutes * 60;
    cJSON *counter = cJSON_Parse("{\\"Car\\":2}");
    publish_occupancy(area, counter, 1700000000123.0);
    cJSON_Delete(counter);
    char *message = cJSON_PrintUnformatted(published_payload);
    char *history = cJSON_PrintUnformatted(recorded);
    assert(message && history && strcmp(message, history) == 0);
    assert(strstr(message, "\\"timestamp\\":1700000000123"));
    cJSON *actual_count = cJSON_GetObjectItem(published_payload, "count");
    if (expected_count)
        assert(cJSON_IsString(actual_count) && strcmp(actual_count->valuestring, expected_count) == 0);
    else
        assert(cJSON_IsNull(actual_count));
    cJSON *periodic = cJSON_GetObjectItem(published_payload, "periodic");
    if (periodic_minutes)
        assert(cJSON_IsNumber(periodic) && periodic->valuedouble == periodic_minutes);
    else
        assert(cJSON_IsNull(periodic));
    cJSON *actual_area = cJSON_GetObjectItem(published_payload, "area");
    if (area)
        assert(cJSON_IsString(actual_area) && strcmp(actual_area->valuestring, area) == 0);
    else
        assert(!actual_area);
    free(message);
    free(history);
}
int main(void) {
    settings = cJSON_Parse("{\\"occupancy\\":{\\"stationary\\":true,\\"moving\\":false,"
        "\\"ageThreshold\\":10,\\"idleThreshold\\":10,\\"holdTime\\":3}}");
    cJSON *stationary = cJSON_Parse("[{\\"class\\":\\"Car\\",\\"age\\":130,"
        "\\"idle\\":120,\\"moving\\":false,\\"cx\\":500,\\"cy\\":500}]");
    cJSON *moving = cJSON_Parse("[{\\"class\\":\\"Car\\",\\"age\\":130,"
        "\\"idle\\":0,\\"moving\\":true,\\"cx\\":500,\\"cy\\":500}]");
    cJSON *raw = build_raw_counter(moving, NULL, 1, 0, 0, 0, NULL, NULL, 0);
    assert(car_count(raw) == 0);
    cJSON_Delete(raw);

    g_area_count = 1;
    g_areas[0].active = 1;
    g_areas[0].id = 1;
    strcpy(g_areas[0].name, "Area 1");
    now = 100;
    ProcessOccupancy(stationary);
    assert(publish_count == 1 && car_count(published) == 1);
    assert(car_count(cJSON_GetObjectItem(recorded, "occupancy")) == 1);
    assert(cJSON_IsNull(cJSON_GetObjectItem(recorded, "periodic")));
    assert(strcmp(cJSON_GetObjectItem(recorded, "count")->valuestring, "Stationary") == 0);
    now = 101;
    ProcessOccupancy(moving);
    assert(publish_count == 1);
    assert(car_count(cJSON_GetObjectItem(recorded, "occupancy")) == 1);
    now = 104;
    ProcessOccupancy(moving);
    assert(publish_count == 2 && car_count(published) == 0);

    cJSON_Delete(g_areas[0].last_published);
    cJSON_Delete(g_areas[0].seen_labels);
    memset(&g_areas[0], 0, sizeof(g_areas[0]));
    g_areas[0].active = 1;
    g_areas[0].id = 1;
    strcpy(g_areas[0].name, "Area 1");
    g_areas[0].acc_sum = cJSON_CreateObject();
    g_occ_periodic = 1;
    int before = publish_count;
    ProcessOccupancy(stationary);
    assert(car_count(status_counter) == 1);
    ProcessOccupancy(moving);
    assert(car_count(status_counter) == 0);
    ProcessOccupancy(stationary);
    assert(publish_count == before);
    periodic_occupancy_cb(NULL);
    assert(publish_count == before + 1);
    assert(fabs(car_count(published) - 0.7) < 0.001);
    assert(fabs(car_count(cJSON_GetObjectItem(recorded, "occupancy")) - 0.7) < 0.001);
    assert(cJSON_GetObjectItem(recorded, "periodic")->valueint == 5);
    assert(strcmp(cJSON_GetObjectItem(recorded, "count")->valuestring, "Stationary") == 0);
    cJSON *mixed = cJSON_Parse("["
        "{\\"id\\":\\"inside\\",\\"class\\":\\"Car\\",\\"age\\":130,\\"idle\\":120,\\"moving\\":false,\\"cx\\":500,\\"cy\\":500},"
        "{\\"id\\":\\"outside\\",\\"class\\":\\"Car\\",\\"age\\":130,\\"idle\\":120,\\"moving\\":false,\\"cx\\":900,\\"cy\\":900},"
        "{\\"id\\":\\"young\\",\\"class\\":\\"Car\\",\\"age\\":5,\\"idle\\":5,\\"moving\\":false,\\"cx\\":500,\\"cy\\":500},"
        "{\\"id\\":\\"moving\\",\\"class\\":\\"Car\\",\\"age\\":130,\\"idle\\":0,\\"moving\\":true,\\"cx\\":500,\\"cy\\":500},"
        "{\\"id\\":\\"other\\",\\"class\\":\\"Human\\",\\"age\\":130,\\"idle\\":120,\\"moving\\":false,\\"cx\\":500,\\"cy\\":500}]");
    g_areas[0].polygon_count = 4;
    int x[] = {100, 800, 800, 100};
    int y[] = {100, 100, 800, 800};
    memcpy(g_areas[0].poly_x, x, sizeof(x));
    memcpy(g_areas[0].poly_y, y, sizeof(y));
    g_areas[1].active = 1;
    g_areas[1].id = 2;
    strcpy(g_areas[1].name, "Area 2");
    g_areas[1].polygon_count = 4;
    memcpy(g_areas[1].poly_x, x, sizeof(x));
    memcpy(g_areas[1].poly_y, y, sizeof(y));
    g_areas[1].acc_sum = cJSON_CreateObject();
    g_area_count = 2;
    ProcessOccupancy(mixed);
    assert(car_count(status_counter) == 1);
    cJSON_Delete(mixed);
    check_report(1, 1, "All", 0, NULL);
    check_report(1, 0, "Moving", 1, "Area 1");
    check_report(0, 1, "Stationary", 7, NULL);
    check_report(0, 0, NULL, 0, "Area 1");
    cJSON_Delete(g_areas[1].acc_sum);
    cJSON_Delete(g_areas[1].seen_labels);
    cJSON_Delete(g_areas[0].acc_sum);
    cJSON_Delete(g_areas[0].seen_labels);
    cJSON_Delete(status_counter);
    cJSON_Delete(published);
    cJSON_Delete(published_payload);
    cJSON_Delete(recorded);
    cJSON_Delete(stationary);
    cJSON_Delete(moving);
    cJSON_Delete(settings);
    return 0;
}
`;
    const directory = fs.mkdtempSync(path.join(os.tmpdir(), 'dataq-occupancy-test-'));
    try {
        const input = path.join(directory, 'occupancy.c');
        const executable = path.join(directory, 'occupancy');
        fs.writeFileSync(input, harness);
        execFileSync('cc', ['-std=gnu11', '-I', app, input, path.join(app, 'cJSON.c'), '-lm', '-o', executable]);
        execFileSync(executable);
    } finally {
        fs.rmSync(directory, { recursive: true, force: true });
    }
});

test('device timestamps truncate microseconds to integer epoch milliseconds', () => {
    const app = path.resolve(__dirname, '../app');
    const source = fs.readFileSync(path.join(app, 'ACAP.c'), 'utf8');
    const first = source.indexOf('double ACAP_DEVICE_Timestamp(void) {');
    const last = source.indexOf('\n}', first);
    assert(first >= 0 && last > first);
    const harness = `
#include <assert.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include "cJSON.h"
static long microseconds;
static int fake_gettimeofday(struct timeval *tv, void *tz) {
    (void)tz;
    tv->tv_sec = 1700000000;
    tv->tv_usec = microseconds;
    return 0;
}
#define gettimeofday fake_gettimeofday
${source.slice(first, last + 2)}
int main(void) {
    microseconds = 123999;
    cJSON *timestamp = cJSON_CreateNumber(ACAP_DEVICE_Timestamp());
    char *serialized = cJSON_PrintUnformatted(timestamp);
    assert(serialized && strcmp(serialized, "1700000000123") == 0);
    free(serialized);
    cJSON_Delete(timestamp);
    microseconds = 999999;
    assert(ACAP_DEVICE_Timestamp() == 1700000000999.0);
    microseconds = 0;
    assert(ACAP_DEVICE_Timestamp() == 1700000000000.0);
    return 0;
}
`;
    const directory = fs.mkdtempSync(path.join(os.tmpdir(), 'dataq-timestamp-test-'));
    try {
        const input = path.join(directory, 'timestamp.c');
        const executable = path.join(directory, 'timestamp');
        fs.writeFileSync(input, harness);
        execFileSync('cc', ['-std=gnu11', '-Wall', '-Wextra', '-Werror', '-I', app,
            input, path.join(app, 'cJSON.c'), '-lm', '-o', executable]);
        execFileSync(executable);
    } finally {
        fs.rmSync(directory, { recursive: true, force: true });
    }
});
