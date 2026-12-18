#ifndef VIDEO_RESOLUTION_H
#define VIDEO_RESOLUTION_H

typedef struct {
    unsigned int width;
    unsigned int height;
} VideoResolution;

void VideoResolution_Consider(VideoResolution *best, VideoResolution candidate,
                              unsigned int target_width, VideoResolution required_aspect);

#endif
