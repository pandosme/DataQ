#define _POSIX_C_SOURCE 200809L
#include <errno.h>
#include <gio/gio.h>
#include <gio/gunixfdlist.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <syslog.h>
#include <unistd.h>
#include <video_scene_subscriber.h>

static volatile sig_atomic_t stopping;

static void stop_probe(int signal_number) {
    (void)signal_number;
    stopping = 1;
}

static void log_error(const char *operation, GError *error) {
    char *remote = error ? g_dbus_error_get_remote_error(error) : NULL;
    syslog(LOG_ERR, "%s failed: %s (%s)", operation,
           error ? error->message : "no error detail", remote ? remote : "local error");
    g_free(remote);
    g_clear_error(&error);
}

static GVariant *call(GDBusConnection *connection, const char *service,
                      const char *method, GVariant *arguments) {
    char *path = g_strdup_printf("/com/axis/%s", service);
    char *destination = g_strdup_printf("com.axis.%s", service);
    char *interface = g_strdup_printf("com.axis.%s.Scene", service);
    GError *error = NULL;
    GVariant *reply = g_dbus_connection_call_sync(connection, destination, path,
        interface, method, arguments, NULL, G_DBUS_CALL_FLAGS_NONE, 15000, NULL, &error);
    if (!reply)
        log_error(method, error);
    g_free(interface);
    g_free(destination);
    g_free(path);
    return reply;
}

static int probe_service(GDBusConnection *connection, gboolean scene_manager,
                         guint duration) {
    const char *service = scene_manager ? "VideoSceneManager1" : "VideoObjectDetection1";
    char *destination = g_strdup_printf("com.axis.%s", service);
    char *path = g_strdup_printf("/com/axis/%s", service);
    char *interface = g_strdup_printf("com.axis.%s.Scene", service);
    GVariantBuilder options;
    GVariant *arguments;
    GError *error = NULL;
    GUnixFDList *descriptors = NULL;
    gint handle = -1;
    guint subscription = 0;
    gint scene_subscription = 0;
    int result = EXIT_FAILURE;
    syslog(LOG_INFO, "Testing %s for %u seconds", destination, duration);

    if (scene_manager) {
        GVariant *channels = call(connection, service, "GetNumberOfChannels", NULL);
        if (channels) {
            char *text = g_variant_print(channels, TRUE);
            syslog(LOG_INFO, "GetNumberOfChannels: %s", text);
            g_free(text);
            g_variant_unref(channels);
        }
        g_variant_builder_init(&options, G_VARIANT_TYPE("a{sb}"));
        g_variant_builder_add(&options, "{sb}", "BOUNDINGBOX_ENABLED", TRUE);
        arguments = g_variant_new("(iia{sb})", SCENE_PROTO_1, 0, &options);
    } else {
        g_variant_builder_init(&options, G_VARIANT_TYPE("a{si}"));
        g_variant_builder_add(&options, "{si}", "RECEIVE_EMPTY_HITS", 1);
        arguments = g_variant_new("(a{si}i)", &options, 0);
    }

    GVariant *reply = g_dbus_connection_call_with_unix_fd_list_sync(connection,
        destination, path, interface, "SubscribeSocket", arguments,
        scene_manager ? G_VARIANT_TYPE("(hi)") : G_VARIANT_TYPE("(hu)"),
        G_DBUS_CALL_FLAGS_NONE, 30000, NULL, &descriptors, NULL, &error);
    if (!reply) {
        log_error("SubscribeSocket", error);
        goto finished;
    }
    if (scene_manager)
        g_variant_get(reply, "(hi)", &handle, &scene_subscription);
    else
        g_variant_get(reply, "(hu)", &handle, &subscription);
    g_variant_unref(reply);

    int socket_fd = descriptors ? g_unix_fd_list_get(descriptors, handle, &error) : -1;
    if (socket_fd < 0) {
        log_error("receive socket descriptor", error);
        goto unsubscribe;
    }
    syslog(LOG_INFO, "%s SubscribeSocket succeeded; fd=%d subscription=%u", service,
           socket_fd, scene_manager ? (guint)scene_subscription : subscription);
    guint64 packets = 0;
    guint64 bytes = 0;
    gint64 deadline = g_get_monotonic_time() + (gint64)duration * G_USEC_PER_SEC;
    result = EXIT_SUCCESS;
    while (!stopping && g_get_monotonic_time() < deadline) {
        struct pollfd watch = {.fd = socket_fd, .events = POLLIN};
        int ready = poll(&watch, 1, 1000);
        if (ready < 0 && errno == EINTR)
            continue;
        if (ready < 0) {
            syslog(LOG_ERR, "poll: %s", strerror(errno));
            result = EXIT_FAILURE;
            break;
        }
        if (!ready)
            continue;
        if (watch.revents & POLLIN) {
            unsigned char buffer[262144];
            ssize_t count = recv(socket_fd, buffer, sizeof(buffer), MSG_DONTWAIT);
            if (count < 0 && (errno == EAGAIN || errno == EINTR))
                continue;
            if (count <= 0) {
                syslog(LOG_ERR, "socket read: %s", count ? strerror(errno) : "closed");
                result = EXIT_FAILURE;
                break;
            }
            packets++;
            bytes += (guint64)count;
            if (packets <= 3) {
                GString *prefix = g_string_new(NULL);
                for (ssize_t offset = 0; offset < count && offset < 16; offset++)
                    g_string_append_printf(prefix, "%02x", buffer[offset]);
                syslog(LOG_INFO, "%s packet=%" G_GUINT64_FORMAT " bytes=%zd prefix=%s",
                       service, packets, count, prefix->str);
                g_string_free(prefix, TRUE);
            }
        }
        if (watch.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            syslog(LOG_ERR, "socket poll events=0x%x", watch.revents);
            result = EXIT_FAILURE;
            break;
        }
    }
    syslog(LOG_INFO, "%s summary: packets=%" G_GUINT64_FORMAT " bytes=%" G_GUINT64_FORMAT,
           service, packets, bytes);
    if (!packets) {
        syslog(LOG_WARNING, "No payload received; subscription success alone does not prove detections");
        result = EXIT_FAILURE;
    }
    close(socket_fd);

unsubscribe:
    reply = call(connection, service, "UnsubscribeSocket",
        scene_manager ? g_variant_new("(i)", scene_subscription) :
                        g_variant_new("(u)", subscription));
    if (reply)
        g_variant_unref(reply);
    else
        result = EXIT_FAILURE;
finished:
    g_clear_object(&descriptors);
    g_free(interface);
    g_free(path);
    g_free(destination);
    return result;
}

int main(int argc, char **argv) {
    openlog("dataqprobe", LOG_PID | LOG_PERROR, LOG_USER);
    if (argc > 3 || (argc > 1 && strcmp(argv[1], "vod") && strcmp(argv[1], "scene"))) {
        fprintf(stderr, "Usage: %s [vod|scene] [seconds: 1-300]\n", argv[0]);
        return EXIT_FAILURE;
    }
    guint duration = 30;
    if (argc > 2) {
        char *end = NULL;
        unsigned long value = strtoul(argv[2], &end, 10);
        if (!*argv[2] || *end || value < 1 || value > 300)
            return EXIT_FAILURE;
        duration = (guint)value;
    }
    signal(SIGINT, stop_probe);
    signal(SIGTERM, stop_probe);
    syslog(LOG_INFO, "Starting uid=%u euid=%u gid=%u; no Data Hub, MQTT or GUI",
           (unsigned)getuid(), (unsigned)geteuid(), (unsigned)getgid());
    GError *error = NULL;
    GDBusConnection *connection = g_bus_get_sync(G_BUS_TYPE_SYSTEM, NULL, &error);
    if (!connection) {
        log_error("connect system bus", error);
        return EXIT_FAILURE;
    }
    int result = probe_service(connection, argc > 1 && !strcmp(argv[1], "scene"), duration);
    g_object_unref(connection);
    closelog();
    return result;
}