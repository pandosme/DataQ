#include <assert.h>
#include <stdio.h>
#include "../app/VideoResolution.h"

int main(void) {
    VideoResolution any = {0, 0}, best = {0, 0};
    VideoResolution_Consider(&best, (VideoResolution){640, 320}, 1280, any);
    VideoResolution_Consider(&best, (VideoResolution){1920, 960}, 1280, any);
    VideoResolution_Consider(&best, (VideoResolution){1280, 640}, 1280, any);
    assert(best.width == 1280 && best.height == 640);

    VideoResolution image = {0, 0};
    VideoResolution_Consider(&image, (VideoResolution){640, 360}, 640, best);
    assert(image.width == 0);
    VideoResolution_Consider(&image, (VideoResolution){1280, 640}, 640, best);
    VideoResolution_Consider(&image, (VideoResolution){640, 320}, 640, best);
    assert(image.width == 640 && image.height == 320);

    best = (VideoResolution){0, 0};
    VideoResolution_Consider(&best, (VideoResolution){320, 256}, 1280, any);
    VideoResolution_Consider(&best, (VideoResolution){800, 640}, 1280, any);
    VideoResolution_Consider(&best, (VideoResolution){0, 0}, 1280, any);
    assert(best.width == 800 && best.height == 640);
    puts("Video resolution selection passed");
    return 0;
}
