#include <assert.h>
#include <stdio.h>
#include "../app/ObjectDetection.c"

static int tracker_count;
static cJSON *last_tracker;
static cJSON *last_detections;

static void capture_detections(cJSON *payload) {
    cJSON_Delete(last_detections);
    last_detections = payload;
}

static void capture_tracker(cJSON *payload, int timer) {
    assert(timer == 0);
    ++tracker_count;
    cJSON_Delete(last_tracker);
    last_tracker = payload;
}

int main(void) {
    detectionsCallback = capture_detections;
    trackerCallback = capture_tracker;
    vod_object_t object = {
        .id = "1", .class_name = "human", .confidence = 40,
        .x = 100, .y = 100, .w = 100, .h = 100, .active = true
    };

    VOD_Data(&object, 1, NULL);
    assert(tracker_count == 0);
    object.confidence = 80;
    VOD_Data(&object, 1, NULL);
    assert(tracker_count == 1);
    assert(cJSON_IsTrue(cJSON_GetObjectItem(last_tracker, "active")));
    assert(cJSON_GetObjectItem(last_tracker, "confidence")->valueint == 80);

    detection_cache_entry_t *entry = g_hash_table_lookup(detectionCache, "1");
    assert(entry);
    entry->distance = 126;
    object.confidence = 55;
    VOD_Data(&object, 1, NULL);
    cJSON *item = cJSON_GetArrayItem(last_detections, 0);
    assert(item);
    assert(cJSON_GetObjectItem(item, "confidence")->valueint == 80);
    assert(cJSON_GetObjectItem(item, "distance")->valueint == 13);

    ObjectDetection_Reset();
    assert(tracker_count == 2);
    assert(cJSON_IsFalse(cJSON_GetObjectItem(last_tracker, "active")));
    assert(cJSON_GetObjectItem(last_tracker, "distance")->valueint == 13);

    cJSON_Delete(last_tracker);
    cJSON_Delete(last_detections);
    g_hash_table_destroy(detectionCache);
    return 0;
}
