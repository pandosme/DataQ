#include "OccupancyHistory.h"
#include <pthread.h>
#include <string.h>
#include <syslog.h>

#define HISTORY_LIMIT 8192
#define LATEST_LIMIT 9
#define HISTORY_WINDOW_MS (24.0 * 60 * 60 * 1000)

static pthread_mutex_t history_mutex = PTHREAD_MUTEX_INITIALIZER;
static cJSON *history[HISTORY_LIMIT];
static cJSON *latest[LATEST_LIMIT];
static size_t first, count;
static double started, last_dropped;

static double report_time(const cJSON *report) {
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(report, "timestamp");
    return cJSON_IsNumber(item) ? item->valuedouble : 0;
}

static const char *report_area(const cJSON *report) {
    const cJSON *area = cJSON_GetObjectItemCaseSensitive(report, "area");
    return cJSON_IsString(area) ? area->valuestring : "";
}

void OccupancyHistory_Init(double now) {
    pthread_mutex_lock(&history_mutex);
    started = now;
    pthread_mutex_unlock(&history_mutex);
}

void OccupancyHistory_Record(const cJSON *report) {
    if (!cJSON_IsObject(report) ||
        !cJSON_IsNumber(cJSON_GetObjectItemCaseSensitive(report, "timestamp")) ||
        !cJSON_IsObject(cJSON_GetObjectItemCaseSensitive(report, "occupancy"))) {
        syslog(LOG_WARNING, "Invalid occupancy report for history");
        return;
    }
    cJSON *entry = cJSON_Duplicate(report, 1);
    cJSON *current = cJSON_Duplicate(report, 1);
    if (!entry || !current) {
        cJSON_Delete(entry);
        cJSON_Delete(current);
        syslog(LOG_WARNING, "Unable to allocate occupancy history");
        return;
    }

    pthread_mutex_lock(&history_mutex);
    double cutoff = report_time(report) - HISTORY_WINDOW_MS;
    while (count && report_time(history[first]) < cutoff) {
        cJSON_Delete(history[first]);
        history[first] = NULL;
        first = (first + 1) % HISTORY_LIMIT;
        count--;
    }
    if (count == HISTORY_LIMIT) {
        if (report_time(history[first]) > last_dropped)
            last_dropped = report_time(history[first]);
        cJSON_Delete(history[first]);
        history[first] = NULL;
        first = (first + 1) % HISTORY_LIMIT;
        count--;
    }
    history[(first + count) % HISTORY_LIMIT] = entry;
    count++;

    size_t slot = LATEST_LIMIT;
    size_t oldest = 0;
    for (size_t i = 0; i < LATEST_LIMIT; i++) {
        if (latest[i] && strcmp(report_area(latest[i]), report_area(report)) == 0) {
            slot = i;
            break;
        }
        if (!latest[i]) {
            if (slot == LATEST_LIMIT) slot = i;
        } else if (!latest[oldest] || report_time(latest[i]) < report_time(latest[oldest])) {
            oldest = i;
        }
    }
    if (slot == LATEST_LIMIT) slot = oldest;
    if (!latest[slot] || report_time(current) >= report_time(latest[slot])) {
        cJSON_Delete(latest[slot]);
        latest[slot] = current;
    } else {
        cJSON_Delete(current);
    }
    pthread_mutex_unlock(&history_mutex);
}

void OccupancyHistory_SetAreas(const char *const *areas, size_t area_count) {
    pthread_mutex_lock(&history_mutex);
    for (size_t i = 0; i < LATEST_LIMIT; i++) {
        if (!latest[i]) continue;
        const char *name = report_area(latest[i]);
        int keep = !area_count && !name[0];
        for (size_t j = 0; j < area_count && !keep; j++)
            keep = strcmp(name, areas[j]) == 0;
        if (!keep) {
            cJSON_Delete(latest[i]);
            latest[i] = NULL;
        }
    }
    pthread_mutex_unlock(&history_mutex);
}

cJSON *OccupancyHistory_Snapshot(double now) {
    cJSON *result = cJSON_CreateObject();
    cJSON *entries = cJSON_CreateArray();
    cJSON *current = cJSON_CreateArray();
    if (!result || !entries || !current) goto fail;
    pthread_mutex_lock(&history_mutex);
    for (size_t i = 0; i < count; i++) {
        cJSON *item = history[(first + i) % HISTORY_LIMIT];
        if (report_time(item) < now - HISTORY_WINDOW_MS) continue;
        cJSON *copy = cJSON_Duplicate(item, 1);
        if (!copy || !cJSON_AddItemToArray(entries, copy)) {
            cJSON_Delete(copy);
            pthread_mutex_unlock(&history_mutex);
            goto fail;
        }
    }
    for (size_t i = 0; i < LATEST_LIMIT; i++) {
        if (!latest[i]) continue;
        cJSON *copy = cJSON_Duplicate(latest[i], 1);
        if (!copy || !cJSON_AddItemToArray(current, copy)) {
            cJSON_Delete(copy);
            pthread_mutex_unlock(&history_mutex);
            goto fail;
        }
    }
    double start = started;
    int truncated = last_dropped >= now - HISTORY_WINDOW_MS && last_dropped > 0;
    pthread_mutex_unlock(&history_mutex);
    if (!cJSON_AddNumberToObject(result, "started", start) ||
        !cJSON_AddBoolToObject(result, "truncated", truncated) ||
        !cJSON_AddItemToObject(result, "history", entries))
        goto fail;
    entries = NULL;
    if (!cJSON_AddItemToObject(result, "latest", current)) goto fail;
    return result;
fail:
    cJSON_Delete(result);
    cJSON_Delete(entries);
    cJSON_Delete(current);
    syslog(LOG_WARNING, "Unable to create occupancy history snapshot");
    return NULL;
}

void OccupancyHistory_Cleanup(void) {
    pthread_mutex_lock(&history_mutex);
    for (size_t i = 0; i < HISTORY_LIMIT; i++) {
        cJSON_Delete(history[i]);
        history[i] = NULL;
    }
    for (size_t i = 0; i < LATEST_LIMIT; i++) {
        cJSON_Delete(latest[i]);
        latest[i] = NULL;
    }
    first = count = 0;
    started = last_dropped = 0;
    pthread_mutex_unlock(&history_mutex);
}
