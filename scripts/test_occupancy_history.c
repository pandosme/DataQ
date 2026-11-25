#include <assert.h>
#include <stdio.h>
#include "../app/OccupancyHistory.h"

static void record(const char *area, double timestamp, double count) {
    cJSON *report = cJSON_CreateObject();
    if (area) cJSON_AddStringToObject(report, "area", area);
    cJSON_AddNumberToObject(report, "timestamp", timestamp);
    cJSON *counter = cJSON_AddObjectToObject(report, "occupancy");
    cJSON_AddNumberToObject(counter, "Car", count);
    OccupancyHistory_Record(report);
    cJSON_Delete(report);
}

static double value(cJSON *report) {
    return cJSON_GetObjectItem(cJSON_GetObjectItem(report, "occupancy"), "Car")->valuedouble;
}

int main(void) {
    const double day = 86400000;
    OccupancyHistory_Init(1000);
    record("Parking", 1000, 1);
    record("Parking", 1100, 2);
    record(NULL, 1200, 0.7);
    cJSON *snapshot = OccupancyHistory_Snapshot(1200);
    cJSON *history = cJSON_GetObjectItem(snapshot, "history");
    cJSON *latest = cJSON_GetObjectItem(snapshot, "latest");
    assert(cJSON_GetArraySize(history) == 3);
    assert(value(cJSON_GetArrayItem(history, 0)) == 1);
    assert(value(cJSON_GetArrayItem(history, 1)) == 2);
    assert(cJSON_GetArraySize(latest) == 2);
    assert(value(cJSON_GetArrayItem(latest, 0)) == 2);
    assert(value(cJSON_GetArrayItem(latest, 1)) == 0.7);
    assert(cJSON_IsFalse(cJSON_GetObjectItem(snapshot, "truncated")));
    cJSON_Delete(snapshot);

    const char *areas[] = { "Parking" };
    OccupancyHistory_SetAreas(areas, 1);
    snapshot = OccupancyHistory_Snapshot(1200);
    assert(cJSON_GetArraySize(cJSON_GetObjectItem(snapshot, "latest")) == 1);
    assert(cJSON_GetArraySize(cJSON_GetObjectItem(snapshot, "history")) == 3);
    cJSON_Delete(snapshot);

    snapshot = OccupancyHistory_Snapshot(day + 1100);
    assert(cJSON_GetArraySize(cJSON_GetObjectItem(snapshot, "history")) == 2);
    assert(cJSON_GetArraySize(cJSON_GetObjectItem(snapshot, "latest")) == 1);
    cJSON_Delete(snapshot);
    OccupancyHistory_Cleanup();

    OccupancyHistory_Init(day);
    for (int i = 0; i < 8193; i++)
        record("Parking", day + i, i);
    snapshot = OccupancyHistory_Snapshot(day + 8192);
    history = cJSON_GetObjectItem(snapshot, "history");
    assert(cJSON_GetArraySize(history) == 8192);
    assert(value(cJSON_GetArrayItem(history, 0)) == 1);
    assert(value(cJSON_GetArrayItem(history, 8191)) == 8192);
    assert(cJSON_IsTrue(cJSON_GetObjectItem(snapshot, "truncated")));
    assert(value(cJSON_GetArrayItem(cJSON_GetObjectItem(snapshot, "latest"), 0)) == 8192);
    cJSON_Delete(snapshot);

    snapshot = OccupancyHistory_Snapshot(2 * day + 8193);
    assert(cJSON_GetArraySize(cJSON_GetObjectItem(snapshot, "history")) == 0);
    assert(cJSON_IsFalse(cJSON_GetObjectItem(snapshot, "truncated")));
    assert(cJSON_GetArraySize(cJSON_GetObjectItem(snapshot, "latest")) == 1);
    cJSON_Delete(snapshot);
    OccupancyHistory_Cleanup();
    return 0;
}
