#include <assert.h>
#include <string.h>
#include "../app/VOD_DDH.c"

static int callback_count;
static vod_object_t last_object;

static void capture(const vod_object_t *objects, size_t count,
                    vod_batch_origin_t origin, void *user_data) {
    (void)user_data;
    assert(origin == VOD_BATCH_REAL);
    for (size_t i = 0; i < count; ++i) {
        last_object = objects[i];
        callback_count++;
    }
}

static void frame(const char *json) {
    cJSON *message = cJSON_Parse(json);
    assert(message);
    process_frame(message, FALSE);
    cJSON_Delete(message);
}

int main(void) {
    object_cache = g_hash_table_new_full(g_str_hash, g_str_equal, free, free);
    assert(object_cache);
    object_callback = capture;
    static_object_mode = TRUE;

    frame("{\"detections\":[{\"object_track_id\":\"old\","
          "\"bounding_box\":{\"left\":0.1,\"top\":0.1,\"right\":0.3,\"bottom\":0.3},"
          "\"class\":{\"type\":\"Human\",\"score\":0.9}}]}");
    assert(callback_count == 1 && last_object.active && !last_object.hidden);
    frame("{\"track_events\":[{\"type\":\"Disappeared\",\"object_track_id\":\"old\"}]}");
    assert(callback_count == 2 && last_object.active && last_object.hidden);
    assert(g_hash_table_lookup(object_cache, "old"));
    frame("{\"detections\":[{\"object_track_id\":\"old\","
          "\"bounding_box\":{\"left\":0.2,\"top\":0.1,\"right\":0.4,\"bottom\":0.3}}]}");
    assert(callback_count == 3 && !last_object.hidden);

    frame("{\"track_events\":[{\"type\":\"TrackEnded\",\"object_track_id\":\"old\"},"
          "{\"type\":\"Rename\",\"from_id\":\"old\",\"to_id\":\"new\"}],"
          "\"detections\":[{\"object_track_id\":\"new\","
          "\"bounding_box\":{\"left\":0.3,\"top\":0.1,\"right\":0.5,\"bottom\":0.3}}]}");
    assert(callback_count == 4 && last_object.active);
    assert(strcmp(last_object.id, "new") == 0);
    assert(strcmp(last_object.previous_id, "old") == 0);
    assert(!g_hash_table_lookup(object_cache, "old"));
    assert(g_hash_table_lookup(object_cache, "new"));

    frame("{\"track_events\":[{\"type\":\"TrackEnded\",\"object_track_id\":\"new\"}]}");
    assert(callback_count == 5 && !last_object.active);
    assert(!g_hash_table_lookup(object_cache, "new"));

    frame("{\"detections\":[{\"object_track_id\":\"hidden\","
          "\"bounding_box\":{\"left\":0.1,\"top\":0.1,\"right\":0.3,\"bottom\":0.3},"
          "\"class\":{\"type\":\"Human\",\"score\":0.9}}]}");
    frame("{\"track_events\":[{\"type\":\"Disappeared\",\"object_track_id\":\"hidden\"}]}");
    frame("{\"track_events\":[{\"type\":\"Rename\",\"from_id\":\"hidden\",\"to_id\":\"renamed\"}]}");
    ddh_cached_object_t *renamed = g_hash_table_lookup(object_cache, "renamed");
    assert(renamed && renamed->object.hidden);
    frame("{\"track_events\":[{\"type\":\"TrackEnded\",\"object_track_id\":\"renamed\"}]}");

    frame("{\"detections\":["
          "{\"object_track_id\":\"a\",\"bounding_box\":{\"left\":0.1,\"top\":0.1,\"right\":0.3,\"bottom\":0.3},"
          "\"class\":{\"type\":\"Human\",\"score\":0.9}},"
          "{\"object_track_id\":\"b\",\"bounding_box\":{\"left\":0.5,\"top\":0.1,\"right\":0.7,\"bottom\":0.3},"
          "\"class\":{\"type\":\"Human\",\"score\":0.9}}]}");
    frame("{\"track_events\":[{\"type\":\"Rename\",\"from_id\":\"a\",\"to_id\":\"b\"}]}");
    assert(!g_hash_table_lookup(object_cache, "a"));
    assert(g_hash_table_lookup(object_cache, "b"));
    assert(!last_object.active && strcmp(last_object.id, "a") == 0);

    guint64 malformed = malformed_sample_count;
    frame("{\"timestamp\":\"2026-01-01T00:00:00Z\"}");
    assert(malformed_sample_count == malformed);
    frame("{\"detections\":{}}");
    assert(malformed_sample_count == malformed + 1);
    g_hash_table_destroy(object_cache);
    return 0;
}
