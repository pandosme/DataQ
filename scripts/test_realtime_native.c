#include <assert.h>
#include <signal.h>
#include "../app/cJSON.h"
#define _ACAP_H_
static const char *ACAP_DEVICE_Prop(const char *name) {
    (void)name;
    return "TESTSERIAL";
}
#include "../app/RealtimeStream.c"

int main(void) {
    signal(SIGPIPE, SIG_IGN);
    assert(topic_feed("prefix/nested/detections/TESTSERIAL", "TESTSERIAL") == DETECTIONS);
    assert(topic_feed("detections/TESTSERIAL/other", "TESTSERIAL") == 0);
    assert(topic_feed("detections/OTHER", "TESTSERIAL") == 0);
    assert(topic_feed("detections/TESTSERIALextra", "TESTSERIAL") == 0);
    assert(topic_feed("unknown/TESTSERIAL", "TESTSERIAL") == 0);
    assert(topic_feed("prefix/event/TESTSERIAL/zone/state", "TESTSERIAL") == EVENTS);
    assert(topic_feed("prefix/occupancy/TESTSERIAL/area", "TESTSERIAL") == OCCUPANCY);
    assert(request_feeds("/local/dataq/realtime/occupancy") == (DETECTIONS | OCCUPANCY));
    assert(request_feeds("/local/dataq/realtime/geospace") == (TRACKERS | GEOSPACE));
    assert(request_feeds("/local/dataq/realtime/unknown") == 0);
    setbuf(stdout, NULL);
    if (!RealtimeStream_Init())
        return 1;
    puts("ready");
    char line[32];
    while (fgets(line, sizeof(line), stdin)) {
        if (strncmp(line, "publish", 7) != 0)
            break;
        const char *topics[] = {
            "prefix/nested/detections/TESTSERIAL",
            "prefix/nested/path/TESTSERIAL",
            "prefix/nested/tracker/TESTSERIAL",
            "prefix/nested/occupancy/TESTSERIAL/area",
            "prefix/nested/geospace/TESTSERIAL",
            "prefix/nested/event/TESTSERIAL/zone/state",
            "prefix/nested/detections/OTHER",
            "prefix/nested/settings/TESTSERIAL"
        };
        for (size_t i = 0; i < sizeof(topics) / sizeof(topics[0]); i++)
            RealtimeStream_Publish(topics[i], "{\n\"value\":\"original\\ntext\"\r\n}");
    }
    RealtimeStream_Cleanup();
    return 0;
}
