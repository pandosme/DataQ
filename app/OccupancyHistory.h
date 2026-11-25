#ifndef OCCUPANCY_HISTORY_H
#define OCCUPANCY_HISTORY_H

#include <stddef.h>
#include "cJSON.h"

void OccupancyHistory_Init(double now);
void OccupancyHistory_Record(const cJSON *report);
void OccupancyHistory_SetAreas(const char *const *areas, size_t count);
cJSON *OccupancyHistory_Snapshot(double now);
void OccupancyHistory_Cleanup(void);

#endif
