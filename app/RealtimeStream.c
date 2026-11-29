#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <syslog.h>
#include <errno.h>
#include <time.h>

/* FastCGI redefines printf, which breaks CivetWeb's format attributes. */
#include "civetweb.h"
#include "ACAP.h"
#include "RealtimeStream.h"

#define REALTIME_PORT "127.0.0.1:39081"
#define REALTIME_MAX_CLIENTS 16
#define REALTIME_MAX_QUEUED_FRAMES 16
#define REALTIME_MAX_QUEUED_BYTES (4 * 1024 * 1024)
#define REALTIME_MAX_FRAME_BYTES (1024 * 1024)

typedef struct RealtimeClient {
    struct mg_connection *connection;
    unsigned int feeds;
    time_t last_write;
    int closed;
    struct RealtimeClient *next;
} RealtimeClient;

typedef struct RealtimeFrame {
    char *payload;
    unsigned int feeds;
    size_t length;
    struct RealtimeFrame *next;
} RealtimeFrame;

static struct mg_context *server;
static RealtimeClient *clients;
static pthread_mutex_t clients_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t clients_changed = PTHREAD_COND_INITIALIZER;
static int stopping;
static size_t client_count;
static pthread_mutex_t frames_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t frames_available = PTHREAD_COND_INITIALIZER;
static pthread_t publisher_thread;
static RealtimeFrame *frames_head;
static RealtimeFrame *frames_tail;
static size_t queued_frames;
static size_t queued_bytes;
static int stop_publisher;
static int publisher_running;

enum { DETECTIONS = 1, PATHS = 2, TRACKERS = 4, OCCUPANCY = 8, GEOSPACE = 16, EVENTS = 32 };

static unsigned int request_feeds(const char *uri) {
    static const struct { const char *path; unsigned int feeds; } routes[] = {
        {"/detections", DETECTIONS},
        {"/paths", PATHS},
        {"/trackers", TRACKERS},
        {"/occupancy", OCCUPANCY},
        {"/geospace", TRACKERS | GEOSPACE},
        {"/events", EVENTS}
    };
    if (!uri)
        return 0;

    const char *feed_path = uri;
    const char *realtime_path = strstr(uri, "/realtime/");
    if (realtime_path) {
        size_t prefix_length = (size_t)(realtime_path - uri);
        static const char app_path[] = "/local/dataq";
        if (prefix_length &&
            (prefix_length != sizeof(app_path) - 1 ||
             strncasecmp(uri, app_path, prefix_length) != 0))
            return 0;
        feed_path = realtime_path + sizeof("/realtime") - 1;
    }

    for (size_t i = 0; i < sizeof(routes) / sizeof(routes[0]); i++)
        if (strcmp(feed_path, routes[i].path) == 0)
            return routes[i].feeds;
    return 0;
}

static unsigned int topic_feed(const char *topic, const char *serial) {
    static const struct { const char *name; unsigned int feed; int children; } types[] = {
        {"detections", DETECTIONS, 0}, {"path", PATHS, 0},
        {"tracker", TRACKERS, 0}, {"occupancy", OCCUPANCY, 1},
        {"geospace", GEOSPACE, 0}, {"event", EVENTS, 1}
    };
    for (size_t i = 0; i < sizeof(types) / sizeof(types[0]); i++) {
        char suffix[128];
        int length = snprintf(suffix, sizeof(suffix), "%s/%s", types[i].name, serial);
        if (length < 0 || (size_t)length >= sizeof(suffix))
            continue;
        for (const char *part = topic; part; part = strchr(part, '/')) {
            if (part != topic)
                part++;
            if (strncmp(part, suffix, (size_t)length) == 0 &&
                (part[length] == '\0' || (types[i].children && part[length] == '/')))
                return types[i].feed;
        }
    }
    return 0;
}

static void log_rejected_request(const struct mg_connection *connection) {
    const struct mg_request_info *request = mg_get_request_info(connection);
    const char *origin = mg_get_header(connection, "Origin");
    const char *host = mg_get_header(connection, "Host");
    const char *forwarded_host = mg_get_header(connection, "X-Forwarded-Host");
    syslog(LOG_WARNING,
           "Rejected realtime request: uri=%s origin=%s host=%s forwarded_host=%s",
           request && request->local_uri ? request->local_uri : "(missing)",
           origin ? origin : "(missing)",
           host ? host : "(missing)",
           forwarded_host ? forwarded_host : "(missing)");
}

static int same_origin_request(const struct mg_connection *connection) {
    const char *origin = mg_get_header(connection, "Origin");
    if (!origin)
        origin = mg_get_header(connection, "Referer");
    const char *host = mg_get_header(connection, "X-Forwarded-Host");
    if (!host)
        host = mg_get_header(connection, "Host");
    if (!origin || !host)
        return 0;
    if (strncmp(origin, "https://", 8) != 0 &&
        strncmp(origin, "http://", 7) != 0)
        return 0;

    const char *origin_host = strstr(origin, "://");
    if (!origin_host)
        return 0;
    origin_host += 3;

    size_t origin_host_length = strcspn(origin_host, "/?#");
    host += strspn(host, " \t");
    size_t host_length = strcspn(host, ",");
    while (host_length && (host[host_length - 1] == ' ' || host[host_length - 1] == '\t'))
        host_length--;
    return host_length > 0 && origin_host_length == host_length &&
           strncasecmp(origin_host, host, origin_host_length) == 0;
}

static int stream_request(struct mg_connection *connection, void *user_data) {
    (void)user_data;
    const struct mg_request_info *request = mg_get_request_info(connection);
    if (!request || !request->local_uri ||
        !request_feeds(request->local_uri)) {
        log_rejected_request(connection);
        mg_send_http_error(connection, 404, "Not Found");
        return 404;
    }
    if (strcmp(request->request_method, "GET") != 0 ||
        request->query_string || !same_origin_request(connection) ||
        !mg_get_header(connection, "Accept") ||
        !strstr(mg_get_header(connection, "Accept"), "text/event-stream") ||
        mg_get_header(connection, "Transfer-Encoding") ||
        (mg_get_header(connection, "Content-Length") &&
         strcmp(mg_get_header(connection, "Content-Length"), "0") != 0)) {
        log_rejected_request(connection);
        mg_send_http_error(connection, 403, "Read-only same-origin stream required");
        return 403;
    }

    RealtimeClient client = {
        .connection = connection,
        .feeds = request_feeds(request->local_uri),
        .last_write = time(NULL)
    };
    pthread_mutex_lock(&clients_mutex);
    if (stopping || client_count >= REALTIME_MAX_CLIENTS) {
        pthread_mutex_unlock(&clients_mutex);
        syslog(LOG_WARNING, "Realtime SSE connection limit reached or service stopping");
        mg_send_http_error(connection, 503, "Stream unavailable");
        return 503;
    }
    int result = mg_printf(connection,
        "HTTP/1.1 200 OK\r\n"
        "Content-Type: text/event-stream\r\n"
        "Cache-Control: no-cache, no-store, no-transform\r\n"
        "X-Accel-Buffering: no\r\n"
        "Connection: close\r\n\r\n"
        "retry: 5000\n: connected\n\n");
    if (result <= 0) {
        pthread_mutex_unlock(&clients_mutex);
        syslog(LOG_WARNING, "Failed to start realtime SSE response");
        return 200;
    }
    client.next = clients;
    clients = &client;
    client_count++;
    while (!stopping && !client.closed)
        pthread_cond_wait(&clients_changed, &clients_mutex);
    RealtimeClient **entry = &clients;
    while (*entry && *entry != &client)
        entry = &(*entry)->next;
    if (*entry)
        *entry = client.next;
    client_count--;
    pthread_mutex_unlock(&clients_mutex);
    return 200;
}

static int log_server_message(const struct mg_connection *connection,
                              const char *message) {
    (void)connection;
    syslog(LOG_WARNING, "Realtime SSE: %s", message);
    return 1;
}

static void discard_frame(RealtimeFrame *frame) {
    if (!frame)
        return;
    free(frame->payload);
    free(frame);
}

static void *publisher_thread_func(void *user_data) {
    (void)user_data;
    for (;;) {
        pthread_mutex_lock(&frames_mutex);
        struct timespec deadline;
        clock_gettime(CLOCK_REALTIME, &deadline);
        deadline.tv_sec += 1;
        while (!frames_head && !stop_publisher) {
            int result = pthread_cond_timedwait(&frames_available, &frames_mutex, &deadline);
            if (result == ETIMEDOUT)
                break;
            if (result != 0) {
                syslog(LOG_ERR, "Realtime SSE queue wait failed: %s", strerror(result));
                stop_publisher = 1;
            }
        }
        if (stop_publisher) {
            pthread_mutex_unlock(&frames_mutex);
            break;
        }

        RealtimeFrame *frame = frames_head;
        if (frame) {
            frames_head = frame->next;
            if (!frames_head)
                frames_tail = NULL;
            queued_frames--;
            queued_bytes -= frame->length;
        }
        pthread_mutex_unlock(&frames_mutex);

        pthread_mutex_lock(&clients_mutex);
        for (RealtimeClient *client = clients; client; client = client->next) {
            if (client->closed)
                continue;
            int send_frame = frame && (frame->feeds & client->feeds);
            time_t now = time(NULL);
            if (!send_frame && now - client->last_write < 10)
                continue;
            int result = mg_write(client->connection,
                                  send_frame ? frame->payload : ": heartbeat\n\n",
                                  send_frame ? frame->length : strlen(": heartbeat\n\n"));
            if (result != (int)(send_frame ? frame->length : strlen(": heartbeat\n\n"))) {
                syslog(LOG_WARNING, "Realtime SSE client disconnected or write failed");
                client->closed = 1;
                pthread_cond_broadcast(&clients_changed);
            } else {
                client->last_write = now;
            }
        }
        pthread_mutex_unlock(&clients_mutex);
        discard_frame(frame);
    }
    return NULL;
}

int RealtimeStream_Init(void) {
    struct mg_callbacks callbacks = {0};
    callbacks.log_message = log_server_message;
    const char *options[] = {
        "listening_ports", REALTIME_PORT,
        "document_root", "/dev/null",
        "num_threads", "18",
        "max_request_size", "8192",
        "request_timeout_ms", "5000",
        NULL
    };

    server = mg_start(&callbacks, NULL, options);
    if (!server) {
        syslog(LOG_ERR, "Failed to start realtime SSE listener on %s",
               REALTIME_PORT);
        return 0;
    }

    stopping = 0;
    stop_publisher = 0;
    if (pthread_create(&publisher_thread, NULL, publisher_thread_func, NULL) != 0) {
        syslog(LOG_ERR, "Failed to start realtime SSE publisher thread");
        mg_stop(server);
        server = NULL;
        return 0;
    }
    pthread_mutex_lock(&frames_mutex);
    publisher_running = 1;
    pthread_mutex_unlock(&frames_mutex);
    mg_set_request_handler(server, "/", stream_request, NULL);
    syslog(LOG_INFO, "Read-only camera SSE feeds listening on loopback");
    return 1;
}

void RealtimeStream_Cleanup(void) {
    pthread_mutex_lock(&clients_mutex);
    stopping = 1;
    pthread_cond_broadcast(&clients_changed);
    pthread_mutex_unlock(&clients_mutex);
    pthread_mutex_lock(&frames_mutex);
    publisher_running = 0;
    stop_publisher = 1;
    pthread_cond_signal(&frames_available);
    pthread_mutex_unlock(&frames_mutex);
    if (server)
        pthread_join(publisher_thread, NULL);

    pthread_mutex_lock(&frames_mutex);
    while (frames_head) {
        RealtimeFrame *frame = frames_head;
        frames_head = frame->next;
        discard_frame(frame);
    }
    frames_tail = NULL;
    queued_frames = 0;
    queued_bytes = 0;
    pthread_mutex_unlock(&frames_mutex);

    if (server) {
        mg_stop(server);
        server = NULL;
    }

}

void RealtimeStream_Publish(const char *topic, const char *payload) {
    const char *serial = ACAP_DEVICE_Prop("serial");
    if (!topic || !payload || !serial)
        return;

    unsigned int feed = topic_feed(topic, serial);
    if (!feed)
        return;

    size_t payload_length = strlen(payload);
    if (payload_length > REALTIME_MAX_FRAME_BYTES) {
        syslog(LOG_WARNING, "Dropped oversized realtime frame");
        return;
    }

    RealtimeFrame *frame = malloc(sizeof(*frame));
    if (!frame) {
        syslog(LOG_ERR, "Unable to allocate realtime frame");
        return;
    }
    cJSON *envelope = cJSON_CreateObject();
    if (!envelope || !cJSON_AddStringToObject(envelope, "topic", topic) ||
        !cJSON_AddStringToObject(envelope, "payload", payload)) {
        cJSON_Delete(envelope);
        free(frame);
        syslog(LOG_ERR, "Unable to allocate realtime envelope");
        return;
    }
    char *encoded = cJSON_PrintUnformatted(envelope);
    cJSON_Delete(envelope);
    if (!encoded) {
        free(frame);
        syslog(LOG_ERR, "Unable to serialize realtime envelope");
        return;
    }
    size_t encoded_length = strlen(encoded);
    frame->payload = malloc(encoded_length + 8);
    if (!frame->payload) {
        free(frame);
        free(encoded);
        syslog(LOG_ERR, "Unable to copy realtime payload");
        return;
    }
    memcpy(frame->payload, "data: ", 6);
    memcpy(frame->payload + 6, encoded, encoded_length);
    memcpy(frame->payload + 6 + encoded_length, "\n\n", 2);
    free(encoded);
    frame->length = encoded_length + 8;
    frame->feeds = feed;
    frame->next = NULL;

    int dropped_frame = 0;
    pthread_mutex_lock(&frames_mutex);
    if (!publisher_running || stop_publisher) {
        pthread_mutex_unlock(&frames_mutex);
        discard_frame(frame);
        return;
    }
    while (frames_head &&
           (queued_frames >= REALTIME_MAX_QUEUED_FRAMES ||
            queued_bytes + frame->length > REALTIME_MAX_QUEUED_BYTES)) {
        RealtimeFrame *dropped = frames_head;
        frames_head = dropped->next;
        if (!frames_head)
            frames_tail = NULL;
        queued_frames--;
        queued_bytes -= dropped->length;
        discard_frame(dropped);
        dropped_frame = 1;
    }
    if (frame->length > REALTIME_MAX_QUEUED_BYTES) {
        pthread_mutex_unlock(&frames_mutex);
        discard_frame(frame);
        syslog(LOG_WARNING, "Dropped realtime frame over queue limit");
        return;
    }
    if (frames_tail)
        frames_tail->next = frame;
    else
        frames_head = frame;
    frames_tail = frame;
    queued_frames++;
    queued_bytes += frame->length;
    pthread_cond_signal(&frames_available);
    pthread_mutex_unlock(&frames_mutex);
    if (dropped_frame)
        syslog(LOG_WARNING, "Dropped queued realtime frames due to slow clients");
}
