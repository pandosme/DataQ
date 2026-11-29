/*------------------------------------------------------------------
 *  Fred Juhlin (2025)
 *------------------------------------------------------------------*/
 
#ifndef ObjectDetection_H
#define ObjectDetection_H

#include "cJSON.h"

typedef void (*ObjectDetection_Callback)( cJSON *detections, cJSON *occupancy );
typedef void (*TrackerDetection_Callback)( cJSON *detections, int timer );
//Subscribers are responsible for deleting the cJSON object.

int		ObjectDetection_Init( ObjectDetection_Callback detections, TrackerDetection_Callback tracker);
void	ObjectDetection_Config( cJSON* data );
void	ObjectDetection_Reset();
void	ObjectDetection_Shutdown(void);
cJSON*	ObjectDetection_Labels(void);
cJSON*	ObjectDetection_Source_Status(void);

#endif