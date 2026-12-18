#include "VideoResolution.h"
#include <stdint.h>

void VideoResolution_Consider(VideoResolution *best, VideoResolution candidate,
                              unsigned int target_width, VideoResolution required_aspect) {
    if (!best || !candidate.width || !candidate.height || !target_width)
        return;
    if (required_aspect.width && required_aspect.height &&
        (uint64_t)candidate.width * required_aspect.height !=
        (uint64_t)candidate.height * required_aspect.width)
        return;

    if (!best->width ||
        (candidate.width >= target_width && best->width < target_width) ||
        (candidate.width >= target_width && best->width >= target_width && candidate.width < best->width) ||
        (candidate.width < target_width && best->width < target_width && candidate.width > best->width))
        *best = candidate;
}
