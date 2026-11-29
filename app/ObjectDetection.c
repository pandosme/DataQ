/**
 * ObjectDetection.c
 * Thread-safe version for detection state management, occupancy, visualization, perspective, and rotation
 * Fred Juhlin 2025, updated for thread safety
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include <syslog.h>
#include <assert.h>
#include <glib.h>
#include <time.h>
#include "ObjectDetection.h"
#include "cJSON.h"
#include "ACAP.h"
#include "VOD.h"

#define LOG(fmt, args...) { syslog(LOG_INFO, fmt, ## args); printf(fmt, ## args); }
#define LOG_WARN(fmt, args...) { syslog(LOG_WARNING, fmt, ## args); printf(fmt, ## args); }
//#define LOG_TRACE(fmt, args...) { syslog(LOG_INFO, fmt, ## args); printf(fmt, ## args); }
#define LOG_TRACE(fmt, args...) {}

#define IDLE_THRESHOLD_PCT 50
#define DIRECTION_CHANGE_THRESHOLD_RAD (M_PI / 4) // 45 degrees
#define STALE_TRACKER_TIMEOUT_MS 5000

typedef struct {
    char name[64];
    char value[64];
} od_attribute_t;

typedef struct {
    const char *key;
    const char *value;
} NameMapEntry;

static const NameMapEntry name_map[] = {
    { "car", "Car" },
    { "truck", "Truck" },
    { "motorcycle_bicycle", "Bike" },
    { "bus", "Bus" },
    { "truck","Truck" },
    { "vehicle_other","Other" },
    { "vehicle","Vehicle" },	
    { "license_plate", "LicensePlate" },
    { "human", "Human" },
    { "human_face", "Head" },
    { "human_head", "Head" },
    { "head", "Head" },
    { "face", "Head" },	
    { "hat", "Hat" },
    { "animal", "Animal" },	
    { "no_hat", "" },
    { "hat_other", "Hat" },
    { "hard_hat", "Helmet" },
    { "bag", "Bag" },
    { "bag_other", "Bag" },
    { "backpack", "Bag" },
    { "suitcase", "Bag" },
    { "red", "Red" },
    { "blue", "Blue" },
    { "black", "Black" },
    { "white", "White" },
    { "green", "Green" },
    { "beige", "Beige" },
    { "yellow", "Yellow" },
    { "gray", "Gray" },
    { "trailer_experimental", "Trailer" },
    { "trailer", "Trailer" },
    { "unknown", "Unknown" }
};

#define NAME_MAP_SIZE (sizeof(name_map) / sizeof(name_map[0]))

typedef struct {
    char id[64];
    char class_name[64];
    int confidence;
    int x, y, w, h;
    int cx, cy;
    int bx, by;
    int dx, dy;
    double timestamp; // ms epoch
    double previousTimestamp; // ms epoch
    double birthTime; // ms epoch
    double occupancyBirthTime; // ms epoch, unaffected by detection sleep
    int prev_cx, prev_cy;
	double prev_angle;
	int directions;
    int distance;
    double age;     // seconds
    bool valid;
    bool idle;
    bool sleep;
    bool trackerSleep;	
	double speed;
	double maxSpeed;	
    double idle_duration; // seconds
    double max_idle_duration; // seconds
    double idle_start_time; // ms epoch
    double last_published_tracker;  //The timestamp the tracker was published
    od_attribute_t *attributes; // Dynamically allocated array
    size_t num_attributes;      // Number of attributes
    bool active;
    bool hidden;
} detection_cache_entry_t;

// ---- THREAD SAFETY ----
static GMutex detection_mutex;

static GHashTable *detectionCache = NULL;

static int config_tracker_confidence = 1;
static int config_min_confidence = 50;
static int config_cog = 0;
static int config_rotation = 0;
static int config_max_idle = 0;
static int config_min_height = 10;
static int config_max_height = 800;
static int config_min_width = 10;
static int config_max_width = 800;
static int config_hanging_objects = 0;
static int config_cutoff_active = 0;   // 0 = disabled, 1 = enabled
static int config_cutoff_x1 = 50;
static int config_cutoff_y1 = 50;
static int config_cutoff_x2 = 950;
static int config_cutoff_y2 = 950;

/* ── Polygon AOI and Exclusion Zones ─────────────────────────────── */
typedef struct { int x, y; } od_poly_pt_t;

#define OD_MAX_POLY_PTS    32
#define OD_MAX_EXCLUSIONS   8

static od_poly_pt_t config_aoi_pts[OD_MAX_POLY_PTS];
static int          config_aoi_n = 0;   /* 0 = no AOI filter (full frame) */

typedef struct {
    od_poly_pt_t pts[OD_MAX_POLY_PTS];
    int          n;
} od_exclusion_t;

static od_exclusion_t config_exclusions[OD_MAX_EXCLUSIONS];
static int            config_exclusion_count = 0;

/* Ray-casting PIP test in 0-1000 canvas space */
static int od_point_in_poly(int px, int py, const od_poly_pt_t *pts, int n) {
    int inside = 0;
    for (int i = 0, j = n - 1; i < n; j = i++) {
        int xi = pts[i].x, yi = pts[i].y;
        int xj = pts[j].x, yj = pts[j].y;
        if (((yi > py) != (yj > py)) &&
            (px < (xj - xi) * (py - yi) / (yj - yi) + xi))
            inside = !inside;
    }
    return inside;
}

static cJSON* config_blacklist = 0;

static ObjectDetection_Callback detectionsCallback = 0;
static TrackerDetection_Callback trackerCallback = 0;

static double get_epoch_ms() {
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    return (double)(ts.tv_sec * 1000 + ts.tv_nsec / 1000000);
}

static void free_attributes(GHashTable *attrs) {
    if (!attrs) return;
    GHashTableIter iter;
    gpointer key, value;
    g_hash_table_iter_init(&iter, attrs);
    while (g_hash_table_iter_next(&iter, &key, &value)) {
        free(key);
        free(value);
    }
    g_hash_table_destroy(attrs);
}

static void free_detection_cache_entry(gpointer data) {
    detection_cache_entry_t *entry = (detection_cache_entry_t*)data;
    if (entry->attributes) free(entry->attributes);
    free(entry);
}

const char* NiceName(const char* input) {
    if (!input) return NULL;
    for (size_t i = 0; i < NAME_MAP_SIZE; ++i) {
        if (strcmp(input, name_map[i].key) == 0) {
            return name_map[i].value;
        }
    }
    return input;
}

static float calc_distance(int x1, int y1, int x2, int y2) {
    int dx = x2 - x1;
    int dy = y2 - y1;
    return sqrtf((float)(dx * dx + dy * dy));
}

static int ObjectDetection_Blacklisted(const char* label) {
    if (!config_blacklist || !label)
        return 0;
    cJSON* item = config_blacklist->child;
    while (item) {
        if (strcmp(label, item->valuestring) == 0)
            return 1;
        item = item->next;
    }
    return 0;
}

static void rotate_bbox(int x, int y, int w, int h, int *rx, int *ry, int *rw, int *rh, int rotation) {
    switch (rotation) {
        case 0:
            *rx = x; *ry = y; *rw = w; *rh = h;
            break;
        case 90:
            *rx = y;
            *ry = 1000 - (x + w);
            *rw = h;
            *rh = w;
            break;
        case 180:
            *rx = 1000 - (x + w);
            *ry = 1000 - (y + h);
            *rw = w;
            *rh = h;
            break;
        case 270:
            *rx = 1000 - (y + h);
            *ry = x;
            *rw = h;
            *rh = w;
            break;
        default:
            *rx = x; *ry = y; *rw = w; *rh = h;
            break;
    }
}

void ObjectDetection_Config(cJSON* data) {
    g_mutex_lock(&detection_mutex);
    LOG_TRACE("%s: Entry\n", __func__);
    if (!data) {
        LOG_WARN("%s: Invalid input\n", __func__);
        g_mutex_unlock(&detection_mutex);
        return;
    }

    config_min_confidence = cJSON_GetObjectItem(data, "confidence") ? cJSON_GetObjectItem(data, "confidence")->valueint : 40;
    config_cog = cJSON_GetObjectItem(data, "cog") ? cJSON_GetObjectItem(data, "cog")->valueint : 0;
    config_rotation = cJSON_GetObjectItem(data, "rotation") ? cJSON_GetObjectItem(data, "rotation")->valueint : 0;
    config_tracker_confidence = cJSON_GetObjectItem(data, "tracker_confidence") ? cJSON_GetObjectItem(data, "tracker_confidence")->valueint : 1;
    config_max_idle = cJSON_GetObjectItem(data, "maxIdle") ? cJSON_GetObjectItem(data, "maxIdle")->valueint : 0;
    config_blacklist = cJSON_GetObjectItem(data, "ignoreClass") ? cJSON_GetObjectItem(data, "ignoreClass") : cJSON_CreateArray();
    config_min_height = cJSON_GetObjectItem(data, "minHeight") ? cJSON_GetObjectItem(data, "minHeight")->valueint : 10;
    config_max_height = cJSON_GetObjectItem(data, "maxHeight") ? cJSON_GetObjectItem(data, "maxHeight")->valueint : 800;
    config_min_width = cJSON_GetObjectItem(data, "minWidth") ? cJSON_GetObjectItem(data, "minWidth")->valueint : 10;
    config_max_width = cJSON_GetObjectItem(data, "maxWidth") ? cJSON_GetObjectItem(data, "maxWidth")->valueint : 800;
    config_hanging_objects = 0;
    cJSON *cutoff = cJSON_GetObjectItem(data, "cutoff");
    if (cutoff) {
        config_cutoff_active = cJSON_GetObjectItem(cutoff, "active") ? cJSON_IsTrue(cJSON_GetObjectItem(cutoff, "active")) : 0;
        config_cutoff_x1 = cJSON_GetObjectItem(cutoff, "x1") ? cJSON_GetObjectItem(cutoff, "x1")->valueint : 50;
        config_cutoff_y1 = cJSON_GetObjectItem(cutoff, "y1") ? cJSON_GetObjectItem(cutoff, "y1")->valueint : 50;
        config_cutoff_x2 = cJSON_GetObjectItem(cutoff, "x2") ? cJSON_GetObjectItem(cutoff, "x2")->valueint : 950;
        config_cutoff_y2 = cJSON_GetObjectItem(cutoff, "y2") ? cJSON_GetObjectItem(cutoff, "y2")->valueint : 950;
    } else {
        config_cutoff_active = 0;
    }

    /* ── Polygon AOI ──────────────────────────────────────────────── */
    config_aoi_n = 0;
    cJSON *aoi_poly = cJSON_GetObjectItem(data, "aoi_polygon");
    if (aoi_poly && cJSON_IsArray(aoi_poly)) {
        int n = cJSON_GetArraySize(aoi_poly);
        if (n > OD_MAX_POLY_PTS) n = OD_MAX_POLY_PTS;
        for (int i = 0; i < n; i++) {
            cJSON *pt = cJSON_GetArrayItem(aoi_poly, i);
            if (!pt) continue;
            cJSON *xi = cJSON_GetObjectItem(pt, "x");
            cJSON *yi = cJSON_GetObjectItem(pt, "y");
            config_aoi_pts[i].x = xi ? xi->valueint : 0;
            config_aoi_pts[i].y = yi ? yi->valueint : 0;
        }
        config_aoi_n = n;
    }
    /* A missing polygon can use the legacy rectangle; an empty one means full frame. */
    if (!aoi_poly) {
        config_aoi_n = 0;
        cJSON *aoi = cJSON_GetObjectItem(data, "aoi");
        if (aoi) {
            int x1 = cJSON_GetObjectItem(aoi,"x1") ? cJSON_GetObjectItem(aoi,"x1")->valueint : 0;
            int y1 = cJSON_GetObjectItem(aoi,"y1") ? cJSON_GetObjectItem(aoi,"y1")->valueint : 0;
            int x2 = cJSON_GetObjectItem(aoi,"x2") ? cJSON_GetObjectItem(aoi,"x2")->valueint : 1000;
            int y2 = cJSON_GetObjectItem(aoi,"y2") ? cJSON_GetObjectItem(aoi,"y2")->valueint : 1000;
            /* Only set if it restricts anything */
            if (!(x1 <= 0 && y1 <= 0 && x2 >= 1000 && y2 >= 1000)) {
                config_aoi_pts[0].x = x1; config_aoi_pts[0].y = y1;
                config_aoi_pts[1].x = x2; config_aoi_pts[1].y = y1;
                config_aoi_pts[2].x = x2; config_aoi_pts[2].y = y2;
                config_aoi_pts[3].x = x1; config_aoi_pts[3].y = y2;
                config_aoi_n = 4;
            }
        }
    }

    /* ── Exclusion Zones ──────────────────────────────────────────── */
    config_exclusion_count = 0;
    cJSON *exclusions = cJSON_GetObjectItem(data, "exclusions");
    if (exclusions && cJSON_IsArray(exclusions)) {
        int ne = cJSON_GetArraySize(exclusions);
        if (ne > OD_MAX_EXCLUSIONS) ne = OD_MAX_EXCLUSIONS;
        for (int i = 0; i < ne; i++) {
            cJSON *zone = cJSON_GetArrayItem(exclusions, i);
            if (!zone) continue;
            cJSON *activeItem = cJSON_GetObjectItem(zone, "active");
            if (activeItem && !cJSON_IsTrue(activeItem)) continue;
            cJSON *poly = cJSON_GetObjectItem(zone, "polygon");
            if (!poly || !cJSON_IsArray(poly)) continue;
            int np = cJSON_GetArraySize(poly);
            if (np < 3) continue;
            if (np > OD_MAX_POLY_PTS) np = OD_MAX_POLY_PTS;
            od_exclusion_t *ex = &config_exclusions[config_exclusion_count];
            ex->n = np;
            for (int j = 0; j < np; j++) {
                cJSON *pt = cJSON_GetArrayItem(poly, j);
                if (!pt) continue;
                cJSON *xi = cJSON_GetObjectItem(pt, "x");
                cJSON *yi = cJSON_GetObjectItem(pt, "y");
                ex->pts[j].x = xi ? xi->valueint : 0;
                ex->pts[j].y = yi ? yi->valueint : 0;
            }
            config_exclusion_count++;
        }
    }
/*	
    cJSON *significantMovement = cJSON_GetObjectItem(data, "significantMovement");
    if (significantMovement) {
		config_significan_upperArea = cJSON_GetObjectItem(significantMovement, "upperArea") ? cJSON_GetObjectItem(significantMovement, "upperArea")->valueint : 30;
		config_significan_lowerArea = cJSON_GetObjectItem(significantMovement, "lowerArea") ? cJSON_GetObjectItem(significantMovement, "lowerArea")->valueint : 70;
		config_significan_line = cJSON_GetObjectItem(significantMovement, "line") ? cJSON_GetObjectItem(significantMovement, "line")->valueint : 400;
	}
*/	
    LOG_TRACE("%s: Exit\n", __func__);
    g_mutex_unlock(&detection_mutex);
	ObjectDetection_Reset();
}


typedef struct {
    cJSON *payload;
    int timer;
} tracker_callback_data_t;

static cJSON* build_tracker_json(detection_cache_entry_t *entry, int timer, bool *should_publish) {
    *should_publish = false;
    cJSON *obj = cJSON_CreateObject();
    if (!obj || !entry || !entry->id) return NULL;
    if( entry->active == true ) {
        if (!entry->valid) { cJSON_Delete(obj); return NULL; }
        if (entry->trackerSleep) { cJSON_Delete(obj); return NULL; }
        if (entry->hidden) { cJSON_Delete(obj); return NULL; }
    }
    const char* label = NiceName(entry->class_name);
    if (!label) { cJSON_Delete(obj); return NULL; }
    if (entry->active && ObjectDetection_Blacklisted(label)) { cJSON_Delete(obj); return NULL; }

    cJSON_AddStringToObject(obj, "class", label);
    cJSON_AddNumberToObject(obj, "confidence", entry->confidence);
    cJSON_AddNumberToObject(obj, "age", entry->age);
    cJSON_AddNumberToObject(obj, "distance", floor(entry->distance/10.0 + 0.5));
    cJSON_AddNumberToObject(obj, "directions", entry->directions);
    cJSON_AddNumberToObject(obj, "x", entry->x);
    cJSON_AddNumberToObject(obj, "y", entry->y);
    cJSON_AddNumberToObject(obj, "w", entry->w);
    cJSON_AddNumberToObject(obj, "h", entry->h);
    cJSON_AddNumberToObject(obj, "cx", entry->cx);
    cJSON_AddNumberToObject(obj, "cy", entry->cy);
    cJSON_AddNumberToObject(obj, "dx", entry->dx);
    cJSON_AddNumberToObject(obj, "dy", entry->dy);
    cJSON_AddNumberToObject(obj, "bx", entry->bx);
    cJSON_AddNumberToObject(obj, "by", entry->by);
    cJSON_AddNumberToObject(obj, "timestamp", entry->timestamp);
    cJSON_AddNumberToObject(obj, "previousTimestamp", entry->previousTimestamp);
    cJSON_AddNumberToObject(obj, "birth", entry->birthTime);
    cJSON_AddNumberToObject(obj, "idle", entry->idle_duration);
    cJSON_AddNumberToObject(obj, "maxIdle", entry->max_idle_duration);
	cJSON_AddNumberToObject(obj, "speed", entry->speed);
	cJSON_AddNumberToObject(obj, "maxSpeed", entry->maxSpeed);
    cJSON_AddStringToObject(obj, "id", entry->id);
    if( entry->sleep && !entry->trackerSleep) {
        cJSON_AddBoolToObject(obj, "active", 0);
        entry->trackerSleep = 1;
    } else {
        cJSON_AddBoolToObject(obj, "active", entry->active);
    }
    for (size_t a = 0; a < entry->num_attributes; ++a) {
        if (strlen(entry->attributes[a].name) && strlen(entry->attributes[a].value)) {
            const char* aKey = entry->attributes[a].name;
            const char* aValue = entry->attributes[a].value;
            if( strcmp("vehicle_type",aKey) == 0 ) {
                cJSON_ReplaceItemInObject(obj,"class",cJSON_CreateString(NiceName(aValue)));
                aKey = 0; aValue = 0;
            }
            if( aKey && strcmp("vehicle_color",aKey) == 0 ) {
                cJSON_AddStringToObject(obj,"color",NiceName(aValue));
                aKey = 0; aValue = 0;
            }
            if( aKey && strcmp("clothing_upper_color",aKey) == 0) {
                cJSON_AddStringToObject(obj,"color",NiceName(aValue));
                aKey = 0; aValue = 0;
            }
            if( aKey && strcmp("clothing_lower_color",aKey) == 0 ) {
                cJSON_AddStringToObject(obj,"color2",NiceName(aValue));
                aKey = 0; aValue = 0;
            }
            if( aKey && strcmp("hat_type",aKey) == 0 ) {
                if( strcmp("no_hat", aValue ) != 0 )
                    cJSON_AddStringToObject(obj,"hat",NiceName(aValue));
                aKey = 0; aValue = 0;
            }
            if( aKey && strcmp("bag_type",aKey) == 0) {
                cJSON_AddStringToObject(obj,"bag",NiceName(aValue));
                aKey = 0; aValue = 0;
            }
            if( aKey && strcmp("human_face_visibility",aKey) == 0) {
                if( strcmp( aValue,"face_non_visible") == 0 )
                    cJSON_AddFalseToObject(obj,"face");
                else
                    cJSON_AddTrueToObject(obj,"face");
                aKey = 0; aValue = 0;
            }
            if( aKey && strcmp("human_pose",aKey) == 0 ) {
                if( strcmp( aValue,"down") == 0 )
                    cJSON_AddTrueToObject(obj,"isOnGround");
                else
                    cJSON_AddFalseToObject(obj,"isOnGround");
                aKey = 0; aValue = 0;
            }
            if( aKey && aValue )
                cJSON_AddStringToObject(obj, entry->attributes[a].name, entry->attributes[a].value);
        }
    }
    entry->last_published_tracker = get_epoch_ms();
    if( !timer )
        entry->previousTimestamp = entry->timestamp;
    *should_publish = true;
    return obj;
}

static void queue_tracker_update(GList **list, cJSON *tracker, int timer) {
    if (!tracker)
        return;
    tracker_callback_data_t *data = malloc(sizeof(*data));
    if (!data) {
        LOG_WARN("%s: Failed to allocate tracker callback\n", __func__);
        cJSON_Delete(tracker);
        return;
    }
    data->payload = tracker;
    data->timer = timer;
    *list = g_list_prepend(*list, data);
}

static cJSON* build_detections_json(GHashTable *cache, GList **tracker_list,
                                    cJSON **occupancy_list) {
    cJSON *arr = cJSON_CreateArray();
    *occupancy_list = cJSON_CreateArray();
    if (!arr || !*occupancy_list) {
        LOG_WARN("%s: Failed to allocate detection snapshots\n", __func__);
        cJSON_Delete(arr);
        cJSON_Delete(*occupancy_list);
        *occupancy_list = NULL;
        return NULL;
    }
    GHashTableIter iter;
    gpointer key, value;
    g_hash_table_iter_init(&iter, cache);
    while (g_hash_table_iter_next(&iter, &key, &value)) {
        detection_cache_entry_t *entry = (detection_cache_entry_t*)value;
        cJSON *obj = cJSON_CreateObject();
        if (!obj || !entry || !entry->id) continue;
        if (!entry->valid || (entry->active && entry->hidden)) { cJSON_Delete(obj); continue; }
        if (entry->active && config_max_idle && entry->idle_duration > config_max_idle)
            entry->sleep = true;
        if (!entry->active || entry->sleep) {
            if (!entry->trackerSleep) {
                bool should_publish = false;
                cJSON *tracker_json = build_tracker_json(entry, 0, &should_publish);
                if (should_publish)
                    queue_tracker_update(tracker_list, tracker_json, 0);
            }
        }
        if (!entry->active) {
            cJSON_Delete(obj);
            continue;
        }
        const char* label = NiceName(entry->class_name);
        if (!label) { cJSON_Delete(obj); continue; }
        if (ObjectDetection_Blacklisted(label)) { cJSON_Delete(obj); continue; }
        cJSON_AddStringToObject(obj, "class", label);
        cJSON_AddNumberToObject(obj, "confidence", entry->confidence);
        cJSON_AddNumberToObject(obj, "age", entry->age);
        cJSON_AddNumberToObject(obj, "distance", floor(entry->distance/10.0 + 0.5));
        cJSON_AddNumberToObject(obj, "x", entry->x);
        cJSON_AddNumberToObject(obj, "y", entry->y);
        cJSON_AddNumberToObject(obj, "w", entry->w);
        cJSON_AddNumberToObject(obj, "h", entry->h);
        cJSON_AddNumberToObject(obj, "cx", entry->cx);
        cJSON_AddNumberToObject(obj, "cy", entry->cy);
        cJSON_AddNumberToObject(obj, "dx", entry->dx);
        cJSON_AddNumberToObject(obj, "dy", entry->dy);
        cJSON_AddNumberToObject(obj, "timestamp", entry->timestamp);
        cJSON_AddNumberToObject(obj, "idle", entry->idle_duration);
        cJSON_AddStringToObject(obj, "id", entry->id);
        cJSON_AddBoolToObject(obj, "active", true);
        for (size_t a = 0; a < entry->num_attributes; ++a) {
            if (strlen(entry->attributes[a].name) && strlen(entry->attributes[a].value)) {
                const char* aKey = entry->attributes[a].name;
                const char* aValue = entry->attributes[a].value;
                if( strcmp("vehicle_type",aKey) == 0 ) {
                    cJSON_ReplaceItemInObject(obj,"class",cJSON_CreateString(NiceName(aValue)));
                    aKey = 0; aValue = 0;
                }
                if( aKey && strcmp("vehicle_color",aKey) == 0) {
                    cJSON_AddStringToObject(obj,"color",NiceName(aValue));
                    aKey = 0; aValue = 0;
                }
                if( aKey && strcmp("clothing_upper_color",aKey) == 0) {
                    cJSON_AddStringToObject(obj,"color",NiceName(aValue));
                    aKey = 0; aValue = 0;
                }
                if( aKey && strcmp("clothing_lower_color",aKey) == 0) {
                    cJSON_AddStringToObject(obj,"color2",NiceName(aValue));
                    aKey = 0; aValue = 0;
                }
                if( aKey && strcmp("hat_type",aKey) == 0) {
                    if( strcmp("no_hat", aValue ) != 0 )
                        cJSON_AddStringToObject(obj,"type",NiceName(aValue));
                    aKey = 0; aValue = 0;
                }
                if( aKey && strcmp("bag_type",aKey) == 0) {
                    cJSON_AddStringToObject(obj,"type",NiceName(aValue));
                    aKey = 0; aValue = 0;
                }
                if( aKey && strcmp("human_face_visibility",aKey) == 0 ) {
                    if( strcmp( aValue,"face_non_visible") == 0 )
                        cJSON_AddFalseToObject(obj,"face");
                    else
                        cJSON_AddTrueToObject(obj,"face");
                    aKey = 0; aValue = 0;
                }
                if( aKey && strcmp("human_pose",aKey) == 0 ) {
                    if( strcmp( aValue,"down") == 0 )
                        cJSON_AddTrueToObject(obj,"isOnGround");
                    else
                        cJSON_AddFalseToObject(obj,"isOnGround");
                    aKey = 0; aValue = 0;
                }
                if( aKey && aValue )
                    cJSON_AddStringToObject(obj, entry->attributes[a].name, entry->attributes[a].value);
            } else {
                LOG_WARN("%s: Invalid attribute or value\n", __func__);
            }
        }
        if (!entry->sleep) {
            cJSON *visible = cJSON_Duplicate(obj, 1);
            if (!visible) {
                LOG_WARN("%s: Failed to duplicate detection\n", __func__);
                cJSON_Delete(obj);
                cJSON_Delete(arr);
                cJSON_Delete(*occupancy_list);
                *occupancy_list = NULL;
                return NULL;
            }
            cJSON_AddItemToArray(arr, visible);
        }
        cJSON *occupancy_age = cJSON_GetObjectItem(obj, "age");
        if (!occupancy_age || !cJSON_AddBoolToObject(obj, "moving", !entry->idle)) {
            LOG_WARN("%s: Failed to add occupancy state\n", __func__);
            cJSON_Delete(obj);
            cJSON_Delete(arr);
            cJSON_Delete(*occupancy_list);
            *occupancy_list = NULL;
            return NULL;
        }
        cJSON_SetNumberValue(occupancy_age,
                             round(10.0 * ((entry->timestamp - entry->occupancyBirthTime) / 1000.0)) / 10.0);
        cJSON_AddItemToArray(*occupancy_list, obj);
    }
    return arr;
}

static od_attribute_t *clone_attributes(const vod_attribute_t *src, size_t num, size_t *out_num) {
    if (!src || num == 0) {
        if (out_num) *out_num = 0;
        return NULL;
    }
    od_attribute_t *dst = calloc(num, sizeof(od_attribute_t));
    if (!dst) {
        if (out_num) *out_num = 0;
        return NULL;
    }
    for (size_t i = 0, j = 0; i < num; ++i) {
        if (!src[i].name || !src[i].value) continue;
        if (strlen(src[i].name) == 0 || strlen(src[i].value) == 0) continue;
        strncpy(dst[j].name, src[i].name, sizeof(dst[j].name) - 1);
        dst[j].name[sizeof(dst[j].name) - 1] = '\0';
        strncpy(dst[j].value, src[i].value, sizeof(dst[j].value) - 1);
        dst[j].value[sizeof(dst[j].value) - 1] = '\0';
        ++j;
        if (out_num) *out_num = j;
    }
    return dst;
}

void
Adjust_For_VehicleType(detection_cache_entry_t *entry) {
    if (!entry || !entry->attributes || entry->num_attributes == 0)
        return;

    for (size_t i = 0; i < entry->num_attributes; ++i) {
        if (strcmp(entry->attributes[i].name, "vehicle_type") == 0) {
            // Set class_name to value, making sure to fit the buffer
            strncpy(entry->class_name, entry->attributes[i].value, sizeof(entry->class_name) - 1);
            entry->class_name[sizeof(entry->class_name) - 1] = '\0';

            // Remove the attribute by shifting the others
            for (size_t j = i; j + 1 < entry->num_attributes; ++j) {
                entry->attributes[j] = entry->attributes[j + 1];
            }
            entry->num_attributes--;
            // Optionally zero out the last slot
            if (entry->num_attributes > 0) {
                entry->attributes[entry->num_attributes].name[0] = '\0';
                entry->attributes[entry->num_attributes].value[0] = '\0';
            }
            break; // Remove only the first "vehicle_type"
        }
    }
}

void distinct_direction_change(detection_cache_entry_t *entry, int cx, int cy) {
    float dx = cx - entry->prev_cx;
    float dy = cy - entry->prev_cy;
    float norm = sqrtf(dx * dx + dy * dy);
    if (norm < 1e-3) {
        // No significant movement, do nothing
        return;
    }
    double cur_angle = atan2(dy, dx); // returns in radians, full [-pi, pi]

    if (isnan(entry->prev_angle)) {
        // First entry—just set angle but don't increment
        entry->prev_angle = cur_angle;
        return;
    }
    double delta = fabs(cur_angle - entry->prev_angle);
    // Normalize to [0,pi]
    if (delta > M_PI)
        delta = 2 * M_PI - delta;
    if (delta > DIRECTION_CHANGE_THRESHOLD_RAD) {
        entry->directions += 1;
    }
    entry->prev_angle = cur_angle;
}

static void VOD_Data(const vod_object_t *objects, size_t num_objects, void *user_data) {
    g_mutex_lock(&detection_mutex);
    if (!detectionCache) {
        detectionCache = g_hash_table_new_full(g_str_hash, g_str_equal, free, free_detection_cache_entry);
        if (!detectionCache) {
            LOG_WARN("Failed to allocate detectionCache");
            g_mutex_unlock(&detection_mutex);
            return;
        }
    }
    double now = get_epoch_ms();
    GHashTableIter iter;
    gpointer key, value;
    GList *pending_tracker_callbacks = NULL;

    for (size_t i = 0; i < num_objects; ++i) {
        const vod_object_t *obj = &objects[i];
        if (!obj || !obj->class_name) continue;
        int rx, ry, rw, rh;
        rotate_bbox(obj->x, obj->y, obj->w, obj->h, &rx, &ry, &rw, &rh, config_rotation);
        int cx, cy;
        if (config_cog == 0) {
            // Center of object
            cx = rx + rw / 2;
            cy = ry + rh / 2;
        } else if (config_cog == 2) {
            // Ceiling (Fisheye): shift object center toward image center,
            // proportional to distance from image center.
            // Image center is at (500, 500) in normalized 0-1000 space.
            double ocx = rx + rw / 2.0;
            double ocy = ry + rh / 2.0;
            double dx = 500.0 - ocx;
            double dy = 500.0 - ocy;
            double dist = sqrt(dx * dx + dy * dy);
            if (dist > 0.5) {
                double r = (double)(rw > rh ? rw : rh) / 2.0 * (dist / 500.0);
                cx = (int)(ocx + r * dx / dist);
                cy = (int)(ocy + r * dy / dist);
                if (cx <    0) cx =    0;
                if (cx > 1000) cx = 1000;
                if (cy <    0) cy =    0;
                if (cy > 1000) cy = 1000;
            } else {
                cx = (int)ocx;
                cy = (int)ocy;
            }
        } else {
            // Bottom-center (feet / wheels)
            cx = rx + rw / 2;
            cy = ry + rh;
        }
        bool valid = true;
        if (obj->confidence < config_min_confidence) valid = false;
        bool inside_aoi = config_aoi_n < 3 || od_point_in_poly(cx, cy, config_aoi_pts, config_aoi_n);
        /* Exclusion zones: center must NOT be inside any active exclusion zone */
        if (valid) {
            for (int ez = 0; ez < config_exclusion_count; ez++) {
                if (od_point_in_poly(cx, cy, config_exclusions[ez].pts, config_exclusions[ez].n)) {
                    valid = false;
                    break;
                }
            }
        }
        if (rw < 5 || rh < 5) valid = false;
        const char *class_name = obj->class_name;
        for (size_t a = 0; obj->attributes && a < obj->num_attributes; ++a) {
            if (obj->attributes[a].name && obj->attributes[a].value &&
                strcmp(obj->attributes[a].name, "vehicle_type") == 0 &&
                obj->attributes[a].value[0]) {
                class_name = obj->attributes[a].value;
                break;
            }
        }
        if (ObjectDetection_Blacklisted(NiceName(class_name))) valid = false;
        if (rw < config_min_width || rh < config_min_height) valid = false;
        if (rw > config_max_width || rh > config_max_height) valid = false;
        detection_cache_entry_t *entry = (detection_cache_entry_t*)g_hash_table_lookup(detectionCache, obj->id);
        if (!entry && obj->previous_id[0]) {
            gpointer old_key = NULL;
            gpointer old_value = NULL;
            if (g_hash_table_steal_extended(detectionCache, obj->previous_id, &old_key, &old_value)) {
                char *new_key = strdup(obj->id);
                if (!new_key) {
                    g_hash_table_insert(detectionCache, old_key, old_value);
                    LOG_WARN("%s: Failed to retain renamed tracker\n", __func__);
                    continue;
                }
                free(old_key);
                entry = old_value;
                g_hash_table_insert(detectionCache, new_key, entry);
            }
        }
        if (obj->active && obj->hidden) {
            if (entry) {
                entry->hidden = true;
                entry->timestamp = now;
            }
            continue;
        }
        if (entry)
            entry->hidden = false;
        if (!valid) {
            if (entry) {
                if (entry->valid && entry->active && !entry->trackerSleep) {
                    entry->active = false;
                    bool should_publish = false;
                    cJSON *tracker_json = build_tracker_json(entry, 0, &should_publish);
                    if (should_publish)
                        queue_tracker_update(&pending_tracker_callbacks, tracker_json, 0);
                }
                g_hash_table_remove(detectionCache, obj->id);
            }
            continue;
        }
        if (!entry) {
            entry = calloc(1, sizeof(detection_cache_entry_t));
            if (!entry) {
                LOG_WARN("Failed to allocate detection_cache_entry_t");
                continue;
            }
            if (!obj->id) {
                free(entry);
                continue;
            }
            strncpy(entry->id, obj->id, sizeof(entry->id)-1);
            entry->id[sizeof(entry->id) - 1] = '\0';
            strncpy(entry->class_name, obj->class_name, sizeof(entry->class_name)-1);
            entry->class_name[sizeof(entry->class_name) - 1] = '\0';
            entry->confidence = obj->confidence;
            entry->x = rx;
            entry->y = ry;
            entry->w = rw;
            entry->h = rh;
            entry->cx = cx;
            entry->cy = cy;
            entry->dx = 0;
            entry->dy = 0;
            entry->bx = cx;
            entry->by = cy;
            entry->birthTime = now;
            entry->occupancyBirthTime = now;
            entry->timestamp = now;
            entry->previousTimestamp = now;
            entry->prev_cx = cx;
            entry->prev_cy = cy;
			entry->prev_angle = NAN;
			entry->directions = 0;
            entry->age = 0.0f;
            entry->max_idle_duration = 0;
            entry->valid = inside_aoi && obj->active;
            entry->idle = false;
			entry->speed = 0;
			entry->maxSpeed = 0;
			entry->sleep = false;
            entry->trackerSleep = false;
            entry->idle_duration = 0.0f;
            entry->idle_start_time = now;
            entry->attributes = clone_attributes(obj->attributes, obj->num_attributes, &entry->num_attributes);
            entry->active = obj->active;
            char *keycopy = strdup(entry->id);
            if (!keycopy) {
                free_detection_cache_entry(entry);
                continue;
            }
			Adjust_For_VehicleType(entry);
			if (entry->valid) {
                bool should_publish = false;
                cJSON *tracker_json = build_tracker_json(entry, 0, &should_publish);
                if (should_publish && tracker_json) {
                    tracker_callback_data_t *cb_data = malloc(sizeof(tracker_callback_data_t));
                    if (cb_data) {
                        cb_data->payload = cJSON_Duplicate(tracker_json, 1);
                        cb_data->timer = 0;
                        pending_tracker_callbacks = g_list_prepend(pending_tracker_callbacks, cb_data);
                    }
                    cJSON_Delete(tracker_json);
                }
            }
            g_hash_table_insert(detectionCache, keycopy, entry);

        } else {
            // Cut-off area guard: detect when an existing tracked object moves outside the
            // defined cut-off boundary.  When the object's center exits the area, it is
            // finalized ("lost").  If VOD later reuses the same ID (the object re-enters),
            // it will be treated as a brand-new object with its own path.
            if (config_cutoff_active && entry->valid) {
                int inside_cutoff = (cx >= config_cutoff_x1 && cx <= config_cutoff_x2 &&
                                     cy >= config_cutoff_y1 && cy <= config_cutoff_y2);
                int was_inside = (entry->cx >= config_cutoff_x1 && entry->cx <= config_cutoff_x2 &&
                                  entry->cy >= config_cutoff_y1 && entry->cy <= config_cutoff_y2);
                if (was_inside && !inside_cutoff) {
                    LOG_TRACE("%s: Object %s exited cutoff area (%d,%d) -> (%d,%d)\n", __func__,
                        entry->id, entry->cx, entry->cy, cx, cy);
                    // Publish death of current identity
                    entry->active = false;
                    bool co_should_publish = false;
                    cJSON *death_json = build_tracker_json(entry, 0, &co_should_publish);
                    if (co_should_publish && death_json) {
                        tracker_callback_data_t *cb_data = malloc(sizeof(tracker_callback_data_t));
                        if (cb_data) {
                            cb_data->payload = cJSON_Duplicate(death_json, 1);
                            cb_data->timer = 0;
                            pending_tracker_callbacks = g_list_prepend(pending_tracker_callbacks, cb_data);
                        }
                        cJSON_Delete(death_json);
                    }
                    // Reinitialize entry as a new object
                    strncpy(entry->class_name, obj->class_name, sizeof(entry->class_name)-1);
                    entry->class_name[sizeof(entry->class_name) - 1] = '\0';
                    entry->active = obj->active;
                    entry->confidence = obj->confidence;
                    entry->x = rx;
                    entry->y = ry;
                    entry->w = rw;
                    entry->h = rh;
                    entry->cx = cx;
                    entry->cy = cy;
                    entry->bx = cx;
                    entry->by = cy;
                    entry->dx = 0;
                    entry->dy = 0;
                    entry->birthTime = now;
                    entry->occupancyBirthTime = now;
                    entry->timestamp = now;
                    entry->previousTimestamp = now;
                    entry->prev_cx = cx;
                    entry->prev_cy = cy;
                    entry->prev_angle = NAN;
                    entry->directions = 0;
                    entry->age = 0.0f;
                    entry->distance = 0;
                    entry->speed = 0;
                    entry->maxSpeed = 0;
                    entry->max_idle_duration = 0;
                    entry->idle_duration = 0.0f;
                    entry->idle_start_time = now;
                    entry->idle = false;
                    entry->sleep = false;
                    entry->trackerSleep = false;
                    if (entry->attributes) {
                        free(entry->attributes);
                        entry->attributes = NULL;
                        entry->num_attributes = 0;
                    }
                    entry->attributes = clone_attributes(obj->attributes, obj->num_attributes, &entry->num_attributes);
                    Adjust_For_VehicleType(entry);
                    // Publish birth tracker for new identity
                    if (entry->valid) {
                        co_should_publish = false;
                        cJSON *birth_json = build_tracker_json(entry, 0, &co_should_publish);
                        if (co_should_publish && birth_json) {
                            tracker_callback_data_t *cb_data = malloc(sizeof(tracker_callback_data_t));
                            if (cb_data) {
                                cb_data->payload = cJSON_Duplicate(birth_json, 1);
                                cb_data->timer = 0;
                                pending_tracker_callbacks = g_list_prepend(pending_tracker_callbacks, cb_data);
                            }
                            cJSON_Delete(birth_json);
                        }
                    }
                    continue;  // Skip normal update processing
                }
            }
            float dist = calc_distance(entry->prev_cx, entry->prev_cy, cx, cy);
            bool moved = dist >= IDLE_THRESHOLD_PCT;
            if (dist < IDLE_THRESHOLD_PCT) {
                if (!entry->idle) {
                    entry->idle = true;
                    entry->idle_start_time = now;
                }
                entry->idle_duration = (now - entry->idle_start_time) / 1000.0f;
                if( entry->idle_duration > entry->max_idle_duration )
                    entry->max_idle_duration = floor((entry->idle_duration*10)+0.5) / 10.0;
            } else {
				distinct_direction_change(entry, cx, cy);
                if( entry->sleep ) {
                    entry->sleep = false;
                    entry->bx = cx;
                    entry->by = cy;
                    entry->dx = 0;
                    entry->dy = 0;
                    entry->birthTime = now;
                    entry->prev_cx = cx;
                    entry->prev_cy = cy;
                    entry->age = 0.0f;
                    entry->max_idle_duration = 0;
                    entry->distance = 0;
                    dist = 0;
                }
                entry->trackerSleep = false;
                entry->distance += dist;
				if( entry->age > 1)
					entry->speed = floor( (entry->distance/entry->age) + 0.5);
				if( entry->speed > entry->maxSpeed )
					entry->maxSpeed = entry->speed;
                entry->idle = false;
                entry->idle_duration = 0.0f;
                entry->idle_start_time = now;
                entry->prev_cx = cx;
                entry->prev_cy = cy;
            }
            if (obj->confidence > entry->confidence)
                entry->confidence = obj->confidence;
            entry->timestamp = now;
            entry->x = rx;
            entry->y = ry;
            entry->w = rw;
            entry->h = rh;
            entry->cx = cx;
            entry->cy = cy;
            entry->dx = cx - entry->bx;
            entry->dy = cy - entry->by;
            entry->age = round(10.0 * ((now - entry->birthTime) / 1000.0)) / 10.0;
            bool became_valid = !entry->valid && inside_aoi && obj->active;
            if (became_valid)
                entry->valid = true;
            if (entry->attributes) {
                free(entry->attributes);
                entry->attributes = NULL;
                entry->num_attributes = 0;
            }
            entry->attributes = clone_attributes(obj->attributes, obj->num_attributes, &entry->num_attributes);
            entry->active = obj->active;
            strncpy(entry->class_name, obj->class_name, sizeof(entry->class_name) - 1);
            entry->class_name[sizeof(entry->class_name) - 1] = '\0';
			Adjust_For_VehicleType(entry);
            if ((moved || became_valid) && entry->valid && entry->active) {
                bool should_publish = false;
                cJSON *tracker_json = build_tracker_json(entry, 0, &should_publish);
                if (should_publish && tracker_json) {
                    tracker_callback_data_t *cb_data = malloc(sizeof(tracker_callback_data_t));
                    if (cb_data) {
                        cb_data->payload = cJSON_Duplicate(tracker_json, 1);
                        cb_data->timer = 0;
                        pending_tracker_callbacks = g_list_prepend(pending_tracker_callbacks, cb_data);
                    }
                    cJSON_Delete(tracker_json);
                }
            }
        }
    }

    // Build detections JSON (this also collects more tracker callbacks)
    cJSON *occupancy_payload = NULL;
    cJSON *detections_payload = build_detections_json(detectionCache, &pending_tracker_callbacks,
                                                       &occupancy_payload);

    // Remove inactive objects
    g_hash_table_iter_init(&iter, detectionCache);
    GList *remove_list = NULL;
    while (g_hash_table_iter_next(&iter, &key, &value)) {
        detection_cache_entry_t *entry = (detection_cache_entry_t*)value;
        if (!entry->active) {
            remove_list = g_list_prepend(remove_list, key);
        }
    }
    for (GList *l = remove_list; l != NULL; l = l->next) {
        g_hash_table_remove(detectionCache, l->data);
    }
    g_list_free(remove_list);

    g_mutex_unlock(&detection_mutex);

    // Now call callbacks WITHOUT holding the mutex
    if (detectionsCallback && detections_payload) {
        detectionsCallback(detections_payload, occupancy_payload);
    } else {
        cJSON_Delete(detections_payload);
        cJSON_Delete(occupancy_payload);
    }

    for (GList *l = pending_tracker_callbacks; l != NULL; l = l->next) {
        tracker_callback_data_t *cb_data = (tracker_callback_data_t*)l->data;
        if (trackerCallback && cb_data->payload) {
            trackerCallback(cb_data->payload, cb_data->timer);
        }
        free(cb_data);
    }
    g_list_free(pending_tracker_callbacks);
}

void ObjectDetection_Reset() {
    g_mutex_lock(&detection_mutex);

    GList *pending_tracker_callbacks = NULL;
    cJSON *detections_payload = NULL;
    cJSON *occupancy_payload = NULL;

    if (detectionCache) {
        // Temporary hash table to hold valid objects for publishing
        GHashTable *validCache = g_hash_table_new_full(g_str_hash, g_str_equal, NULL, NULL);

        GHashTableIter iter;
        gpointer key, value;
        g_hash_table_iter_init(&iter, detectionCache);
        while (g_hash_table_iter_next(&iter, &key, &value)) {
            detection_cache_entry_t *entry = (detection_cache_entry_t*)value;
            if (entry->valid) {
                // Set active to false before publishing
                entry->active = false;
                // Insert into validCache for publishing
                g_hash_table_insert(validCache, key, entry);
            }
        }

        // Build detections for valid objects
        detections_payload = build_detections_json(validCache, &pending_tracker_callbacks,
                                                    &occupancy_payload);

        // Destroy the old cache
        g_hash_table_destroy(detectionCache);
        detectionCache = NULL;

        // Destroy the temporary validCache (does not free keys/values)
        g_hash_table_destroy(validCache);
    }

    // Create a new empty cache
    detectionCache = g_hash_table_new_full(g_str_hash, g_str_equal, free, free_detection_cache_entry);

    g_mutex_unlock(&detection_mutex);

    // Now call callbacks WITHOUT holding the mutex
    if (detectionsCallback && detections_payload) {
        detectionsCallback(detections_payload, occupancy_payload);
    } else {
        cJSON_Delete(detections_payload);
        cJSON_Delete(occupancy_payload);
    }

    for (GList *l = pending_tracker_callbacks; l != NULL; l = l->next) {
        tracker_callback_data_t *cb_data = (tracker_callback_data_t*)l->data;
        if (trackerCallback && cb_data->payload) {
            trackerCallback(cb_data->payload, cb_data->timer);
        }
        free(cb_data);
    }
    g_list_free(pending_tracker_callbacks);
}

gboolean update_trackers(gpointer user_data) {
    g_mutex_lock(&detection_mutex);
    if( !detectionCache ) {
        g_mutex_unlock(&detection_mutex);
        return TRUE;
    }
    double now = get_epoch_ms();
    GHashTableIter iter;
    gpointer key, value;
    GList *pending_callbacks = NULL;

    g_hash_table_iter_init(&iter, detectionCache);
    while (g_hash_table_iter_next(&iter, &key, &value)) {
        detection_cache_entry_t *entry = (detection_cache_entry_t*)value;
        if (now - entry->timestamp > STALE_TRACKER_TIMEOUT_MS) {
            if (entry->valid && entry->active) {
                entry->active = false;
                bool should_publish = false;
                cJSON *death_json = build_tracker_json(entry, 0, &should_publish);
                if (should_publish && death_json) {
                    tracker_callback_data_t *cb_data = malloc(sizeof(tracker_callback_data_t));
                    if (cb_data) {
                        cb_data->payload = cJSON_Duplicate(death_json, 1);
                        cb_data->timer = 0;
                        pending_callbacks = g_list_prepend(pending_callbacks, cb_data);
                    }
                    cJSON_Delete(death_json);
                }
            }
            g_hash_table_iter_remove(&iter);
            continue;
        }
        if( entry->active == true && !entry->hidden && now - entry->last_published_tracker > 1500 ) {
            bool should_publish = false;
            cJSON *tracker_json = build_tracker_json(entry, 1, &should_publish);
            if (should_publish && tracker_json) {
                tracker_callback_data_t *cb_data = malloc(sizeof(tracker_callback_data_t));
                if (cb_data) {
                    cb_data->payload = cJSON_Duplicate(tracker_json, 1);
                    cb_data->timer = 1;
                    pending_callbacks = g_list_prepend(pending_callbacks, cb_data);
                }
                cJSON_Delete(tracker_json);
            }
        }
    }
    g_mutex_unlock(&detection_mutex);

    // Call callbacks WITHOUT holding the mutex
    for (GList *l = pending_callbacks; l != NULL; l = l->next) {
        tracker_callback_data_t *cb_data = (tracker_callback_data_t*)l->data;
        if (trackerCallback && cb_data->payload) {
            trackerCallback(cb_data->payload, cb_data->timer);
        }
        free(cb_data);
    }
    g_list_free(pending_callbacks);

    return TRUE;
}

static void VOD_DataHub(const vod_object_t *objects, size_t num_objects,
                        vod_batch_origin_t origin, void *user_data) {
    if (origin == VOD_BATCH_RESET) {
        ObjectDetection_Reset();
        return;
    }
    VOD_Data(objects, num_objects, user_data);
}

int ObjectDetection_Init(ObjectDetection_Callback detections, TrackerDetection_Callback tracker) {
    g_mutex_lock(&detection_mutex);
    LOG_TRACE("%s: Entry\n",__func__);
    detectionsCallback = detections;
    trackerCallback = tracker;
    if (!detectionCache)
        detectionCache = g_hash_table_new_full(g_str_hash, g_str_equal, free, free_detection_cache_entry);
	int allow_predictions = 0;
	cJSON* settings = ACAP_Get_Config("settings");
	cJSON* scene = settings?cJSON_GetObjectItem(settings,"scene"):0;
	cJSON* tracker_confidence = scene?cJSON_GetObjectItem(scene,"tracker_confidence"):0;
	if( tracker_confidence && tracker_confidence->type==cJSON_False)
		allow_predictions = 1;

    static const char *const known_labels[] = {
        "Human", "Head", "Car", "Truck", "Bus", "Bike", "Vehicle", "Other",
        "LicensePlate", "Animal", "Hat", "Helmet", "Bag", "Trailer", "Unknown"
    };
    cJSON* labels = cJSON_CreateStringArray(known_labels,
        sizeof(known_labels) / sizeof(known_labels[0]));
    if (labels) {
        ACAP_STATUS_SetObject("detections", "labels", labels);
        cJSON_Delete(labels);
    } else {
        LOG_WARN("%s: Failed to create the detection label list\n", __func__);
    }

    cJSON* topic = scene ? cJSON_GetObjectItem(scene, "dataHubTopic") : NULL;
    if (topic && (!cJSON_IsString(topic) || !VOD_Set_Topic(topic->valuestring))) {
        LOG_WARN("%s: Invalid scene.dataHubTopic; detection source not started\n", __func__);
        g_mutex_unlock(&detection_mutex);
        return 0;
    }
    if (!topic && scene && cJSON_IsTrue(cJSON_GetObjectItem(scene, "staticObjectsExperimental")))
        VOD_Set_Static_Object_Mode(true);

    if (VOD_Init(0, VOD_DataHub, NULL, allow_predictions) != 0) {
        LOG_WARN("%s: Object detection service failed\n", __func__);
        LOG_TRACE("%s: Exit\n",__func__);
        g_mutex_unlock(&detection_mutex);
        return 0;
    }

    g_timeout_add_seconds(1, update_trackers, NULL);	
    LOG_TRACE("%s: Exit\n",__func__);
    g_mutex_unlock(&detection_mutex);

    return 1;
}

cJSON* ObjectDetection_Labels(void) {
    cJSON* status = ACAP_STATUS_Group("detections");
    if (!status) {
        LOG("%s: No 'detections' status group found\n", __func__);
        return NULL;
    }
    cJSON* labels = cJSON_GetObjectItem(status, "labels");
    if (!labels) {
        LOG_WARN("%s: No 'labels' item in detections status group\n", __func__);
        return NULL;
    }
    return cJSON_Duplicate(labels, 1);
}

cJSON* ObjectDetection_Source_Status(void) {
    return VOD_Detector_Information();
}

void ObjectDetection_Shutdown(void) {
    VOD_Shutdown();
    g_mutex_lock(&detection_mutex);
    if (detectionCache) {
        g_hash_table_destroy(detectionCache);
        detectionCache = NULL;
    }
    detectionsCallback = NULL;
    trackerCallback = NULL;
    g_mutex_unlock(&detection_mutex);
}