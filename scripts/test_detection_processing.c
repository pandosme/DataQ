#include <assert.h>
#include <stdio.h>
#include "../app/ObjectDetection.c"

static int tracker_count;
static cJSON *last_tracker;
static cJSON *last_detections;
static cJSON *last_occupancy;

static void capture_detections(cJSON *payload, cJSON *occupancy) {
    cJSON_Delete(last_detections);
    cJSON_Delete(last_occupancy);
    last_detections = payload;
    last_occupancy = occupancy;
}

static void capture_tracker(cJSON *payload, int timer) {
    assert(timer == 0);
    ++tracker_count;
    cJSON_Delete(last_tracker);
    last_tracker = payload;
}

static void check_epoch_milliseconds(cJSON *object, const char *field) {
    cJSON *item = cJSON_GetObjectItem(object, field);
    assert(cJSON_IsNumber(item));
    assert(item->valuedouble >= 1000000000000.0);
    assert(item->valuedouble == floor(item->valuedouble));
    char *serialized = cJSON_PrintUnformatted(item);
    assert(serialized && !strchr(serialized, '.') && !strchr(serialized, 'e'));
    free(serialized);
}

static void check_filter_transition(vod_object_t *object, void (*filter)(vod_object_t *)) {
    int before = tracker_count;
    VOD_Data(object, 1, NULL);
    assert(cJSON_GetArraySize(last_detections) == 1);
    assert(tracker_count == before + 1);
    assert(cJSON_IsTrue(cJSON_GetObjectItem(last_tracker, "active")));
    int last_x = cJSON_GetObjectItem(last_tracker, "x")->valueint;

    filter(object);
    VOD_Data(object, 1, NULL);
    assert(cJSON_GetArraySize(last_detections) == 0);
    assert(cJSON_GetArraySize(last_occupancy) == 0);
    assert(tracker_count == before + 2);
    assert(cJSON_IsFalse(cJSON_GetObjectItem(last_tracker, "active")));
    assert(cJSON_GetObjectItem(last_tracker, "x")->valueint == last_x);
    assert(g_hash_table_lookup(detectionCache, object->id) == NULL);

    VOD_Data(object, 1, NULL);
    assert(cJSON_GetArraySize(last_detections) == 0);
    assert(tracker_count == before + 2);
}

static void move_into_exclusion(vod_object_t *object) { object->x = 400; }
static void lower_confidence(vod_object_t *object) { object->confidence = 20; }
static void shrink_object(vod_object_t *object) { object->w = 5; }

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
    check_epoch_milliseconds(last_tracker, "timestamp");
    check_epoch_milliseconds(last_tracker, "birth");
    check_epoch_milliseconds(cJSON_GetArrayItem(last_detections, 0), "timestamp");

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

    cJSON *scene = cJSON_Parse("{\"aoi_polygon\":[],\"aoi\":{\"x1\":50,\"y1\":50,\"x2\":950,\"y2\":950}}");
    ObjectDetection_Config(scene);
    assert(config_aoi_n == 0);
    cJSON_Delete(scene);
    object = (vod_object_t) {
        .id = "full-frame", .class_name = "human", .confidence = 80,
        .x = -30, .y = 100, .w = 100, .h = 100, .active = true
    };
    VOD_Data(&object, 1, NULL);
    assert(cJSON_GetObjectItem(last_tracker, "bx")->valueint == 20);
    object.x = 930;
    VOD_Data(&object, 1, NULL);
    assert(cJSON_GetObjectItem(last_tracker, "cx")->valueint == 980);
    object.x = 940;
    object.active = false;
    VOD_Data(&object, 1, NULL);
    assert(cJSON_IsFalse(cJSON_GetObjectItem(last_tracker, "active")));
    assert(cJSON_GetObjectItem(last_tracker, "cx")->valueint == 990);
    ObjectDetection_Reset();

    scene = cJSON_Parse("{\"aoi\":{\"x1\":50,\"y1\":50,\"x2\":950,\"y2\":950}}");
    ObjectDetection_Config(scene);
    assert(config_aoi_n == 4);
    assert(config_aoi_pts[0].x == 50 && config_aoi_pts[2].x == 950);
    cJSON_Delete(scene);

    object = (vod_object_t) {
        .id = "aoi", .class_name = "human", .confidence = 80,
        .x = -30, .y = 100, .w = 100, .h = 100, .active = true
    };
    config_aoi_pts[0] = (od_poly_pt_t) {200, 0};
    config_aoi_pts[1] = (od_poly_pt_t) {600, 0};
    config_aoi_pts[2] = (od_poly_pt_t) {600, 1000};
    config_aoi_pts[3] = (od_poly_pt_t) {200, 1000};
    config_aoi_n = 4;
    int before_aoi = tracker_count;
    VOD_Data(&object, 1, NULL);
    assert(tracker_count == before_aoi);
    assert(cJSON_GetArraySize(last_detections) == 0);
    object.x = 250;
    VOD_Data(&object, 1, NULL);
    assert(tracker_count == before_aoi + 1);
    assert(cJSON_GetObjectItem(last_tracker, "bx")->valueint == 20);
    assert(cJSON_GetObjectItem(last_tracker, "cx")->valueint == 300);
    assert(cJSON_GetArraySize(last_detections) == 1);
    assert(cJSON_IsTrue(cJSON_GetObjectItem(last_tracker, "active")));
    object.x = 910;
    VOD_Data(&object, 1, NULL);
    assert(tracker_count == before_aoi + 2);
    assert(cJSON_IsTrue(cJSON_GetObjectItem(last_tracker, "active")));
    assert(cJSON_GetObjectItem(last_tracker, "cx")->valueint == 960);
    assert(cJSON_GetObjectItem(last_tracker, "bx")->valueint == 20);
    object.x = 940;
    object.active = false;
    VOD_Data(&object, 1, NULL);
    assert(tracker_count == before_aoi + 3);
    assert(cJSON_IsFalse(cJSON_GetObjectItem(last_tracker, "active")));
    assert(cJSON_GetObjectItem(last_tracker, "cx")->valueint == 990);
    assert(cJSON_GetObjectItem(last_tracker, "bx")->valueint == 20);
    assert(g_hash_table_lookup(detectionCache, object.id) == NULL);

    strcpy(object.id, "never-enters");
    object.x = -30;
    object.active = true;
    before_aoi = tracker_count;
    VOD_Data(&object, 1, NULL);
    object.active = false;
    VOD_Data(&object, 1, NULL);
    assert(tracker_count == before_aoi);
    assert(cJSON_GetArraySize(last_detections) == 0);
    ObjectDetection_Reset();
    config_aoi_n = 0;
    object.active = true;

    config_exclusion_count = 1;
    config_exclusions[0].n = 4;
    config_exclusions[0].pts[0] = (od_poly_pt_t) {350, 0};
    config_exclusions[0].pts[1] = (od_poly_pt_t) {550, 0};
    config_exclusions[0].pts[2] = (od_poly_pt_t) {550, 1000};
    config_exclusions[0].pts[3] = (od_poly_pt_t) {350, 1000};
    object.id[0] = 'e';
    check_filter_transition(&object, move_into_exclusion);
    config_exclusion_count = 0;

    object.x = 100;
    object.id[0] = 'c';
    check_filter_transition(&object, lower_confidence);
    object.confidence = 80;
    object.id[0] = 's';
    check_filter_transition(&object, shrink_object);

    object.w = 100;
    object.id[0] = 'l';
    config_blacklist = cJSON_Parse("[\"Car\"]");
    vod_attribute_t type = { .name = "vehicle_type", .value = "car" };
    strcpy(object.class_name, "vehicle");
    object.attributes = &type;
    object.num_attributes = 1;
    int before = tracker_count;
    VOD_Data(&object, 1, NULL);
    assert(cJSON_GetArraySize(last_detections) == 0);
    assert(tracker_count == before);
    assert(g_hash_table_lookup(detectionCache, object.id) == NULL);

    strcpy(object.class_name, "human");
    object.attributes = NULL;
    object.num_attributes = 0;
    VOD_Data(&object, 1, NULL);
    assert(cJSON_GetArraySize(last_detections) == 1);
    before = tracker_count;
    strcpy(object.class_name, "vehicle");
    object.attributes = &type;
    object.num_attributes = 1;
    VOD_Data(&object, 1, NULL);
    assert(cJSON_GetArraySize(last_detections) == 0);
    assert(tracker_count == before + 1);
    assert(cJSON_IsFalse(cJSON_GetObjectItem(last_tracker, "active")));
    assert(strcmp(cJSON_GetObjectItem(last_tracker, "class")->valuestring, "Human") == 0);

    strcpy(object.class_name, "car");
    object.attributes = NULL;
    object.num_attributes = 0;
    cJSON_Delete(config_blacklist);
    config_blacklist = NULL;
    VOD_Data(&object, 1, NULL);
    assert(cJSON_GetArraySize(last_detections) == 1);
    before = tracker_count;
    config_blacklist = cJSON_Parse("[\"Car\"]");
    ObjectDetection_Reset();
    assert(cJSON_GetArraySize(last_detections) == 0);
    assert(tracker_count == before + 1);
    assert(cJSON_IsFalse(cJSON_GetObjectItem(last_tracker, "active")));
    cJSON_Delete(config_blacklist);
    config_blacklist = NULL;

    strcpy(object.class_name, "human");
    VOD_Data(&object, 1, NULL);
    entry = g_hash_table_lookup(detectionCache, object.id);
    assert(entry);
    entry->idle = true;
    entry->occupancyBirthTime = get_epoch_ms() - 70000;
    entry->birthTime = entry->occupancyBirthTime;
    entry->idle_start_time = get_epoch_ms() - 61000;
    config_max_idle = 60;
    before = tracker_count;
    VOD_Data(&object, 1, NULL);
    assert(cJSON_GetArraySize(last_detections) == 0);
    assert(cJSON_GetArraySize(last_occupancy) == 1);
    assert(cJSON_GetObjectItem(cJSON_GetArrayItem(last_occupancy, 0), "idle")->valuedouble > 60);
    assert(cJSON_IsFalse(cJSON_GetObjectItem(cJSON_GetArrayItem(last_occupancy, 0), "moving")));
    assert(tracker_count == before + 1);
    assert(cJSON_IsFalse(cJSON_GetObjectItem(last_tracker, "active")));
    object.x += 60;
    VOD_Data(&object, 1, NULL);
    assert(cJSON_GetArraySize(last_occupancy) == 1);
    assert(cJSON_GetObjectItem(cJSON_GetArrayItem(last_occupancy, 0), "idle")->valuedouble == 0);
    assert(cJSON_IsTrue(cJSON_GetObjectItem(cJSON_GetArrayItem(last_occupancy, 0), "moving")));
    assert(cJSON_GetArraySize(last_detections) == 1);
    assert(cJSON_GetObjectItem(cJSON_GetArrayItem(last_occupancy, 0), "age")->valuedouble >= 70);
    assert(cJSON_GetObjectItem(cJSON_GetArrayItem(last_detections, 0), "age")->valuedouble < 1);
    VOD_Data(&object, 1, NULL);
    entry->idle_start_time = get_epoch_ms() - 11000;
    VOD_Data(&object, 1, NULL);
    assert(cJSON_IsFalse(cJSON_GetObjectItem(cJSON_GetArrayItem(last_occupancy, 0), "moving")));
    assert(cJSON_GetObjectItem(cJSON_GetArrayItem(last_occupancy, 0), "age")->valuedouble >= 70);
    assert(cJSON_GetObjectItem(cJSON_GetArrayItem(last_occupancy, 0), "idle")->valuedouble >= 10);
    config_max_idle = 0;
    ObjectDetection_Reset();

    VOD_Data(&object, 1, NULL);
    assert(cJSON_GetArraySize(last_detections) == 1);
    before = tracker_count;
    object.active = false;
    VOD_Data(&object, 1, NULL);
    assert(cJSON_GetArraySize(last_detections) == 0);
    assert(tracker_count == before + 1);
    assert(cJSON_IsFalse(cJSON_GetObjectItem(last_tracker, "active")));

    object = (vod_object_t) {
        .id = "original-track", .class_name = "Human", .confidence = 80,
        .x = 100, .y = 100, .w = 100, .h = 100, .active = true
    };
    VOD_DataHub(&object, 1, VOD_BATCH_REAL, NULL);
    before = tracker_count;
    object.hidden = true;
    VOD_DataHub(&object, 1, VOD_BATCH_REAL, NULL);
    assert(cJSON_GetArraySize(last_detections) == 0);
    assert(cJSON_GetArraySize(last_occupancy) == 0);
    assert(tracker_count == before);
    assert(g_hash_table_lookup(detectionCache, object.id));

    object.hidden = false;
    strcpy(object.previous_id, object.id);
    strcpy(object.id, "renamed-track");
    object.x = 200;
    VOD_DataHub(&object, 1, VOD_BATCH_REAL, NULL);
    assert(!g_hash_table_lookup(detectionCache, "original-track"));
    assert(g_hash_table_lookup(detectionCache, "renamed-track"));
    assert(strcmp(cJSON_GetObjectItem(last_tracker, "id")->valuestring, "original-track") == 0);
    assert(cJSON_GetObjectItem(last_tracker, "bx")->valueint == 150);
    assert(cJSON_GetArraySize(last_detections) == 1);
    object.active = false;
    VOD_DataHub(&object, 1, VOD_BATCH_REAL, NULL);
    assert(cJSON_IsFalse(cJSON_GetObjectItem(last_tracker, "active")));
    assert(strcmp(cJSON_GetObjectItem(last_tracker, "id")->valuestring, "original-track") == 0);

    object = (vod_object_t) {
        .id = "reset-track", .class_name = "Human", .confidence = 80,
        .x = 100, .y = 100, .w = 100, .h = 100, .active = true
    };
    VOD_DataHub(&object, 1, VOD_BATCH_REAL, NULL);
    before = tracker_count;
    VOD_DataHub(NULL, 0, VOD_BATCH_RESET, NULL);
    assert(tracker_count == before + 1);
    assert(cJSON_IsFalse(cJSON_GetObjectItem(last_tracker, "active")));
    assert(!g_hash_table_lookup(detectionCache, object.id));

    cJSON_Delete(last_tracker);
    cJSON_Delete(last_detections);
    cJSON_Delete(last_occupancy);
    g_hash_table_destroy(detectionCache);
    return 0;
}
