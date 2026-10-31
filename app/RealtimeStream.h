#ifndef _REALTIME_STREAM_H_
#define _REALTIME_STREAM_H_

int RealtimeStream_Init(void);
void RealtimeStream_Cleanup(void);
void RealtimeStream_Publish(const char *topic, const char *payload);

#endif
