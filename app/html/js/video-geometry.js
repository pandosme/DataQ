function getVideoGeometry(aspect, rotation = 0) {
    const match = /^(\d+):(\d+)$/.exec(aspect);
    const aspectWidth = match ? Number(match[1]) : 0;
    const aspectHeight = match ? Number(match[2]) : 0;
    if (!Number.isSafeInteger(aspectWidth) || !Number.isSafeInteger(aspectHeight) ||
        aspectWidth <= 0 || aspectHeight <= 0) {
        throw new RangeError('Invalid camera aspect ratio: ' + aspect);
    }

    const legacyResolutions = {
        '16:9': [1280, 720],
        '4:3': [800, 600],
        '1:1': [640, 640],
        '16:10': [800, 500]
    };
    let resolution = legacyResolutions[aspect];
    if (!resolution) {
        let a = aspectWidth, b = aspectHeight;
        while (b) { const remainder = a % b; a = b; b = remainder; }
        const unitWidth = aspectWidth / a;
        const unitHeight = aspectHeight / a;
        const scale = 2 * Math.floor(1280 / Math.max(unitWidth, unitHeight) / 2);
        if (scale < 2) throw new RangeError('Unsupported camera aspect ratio: ' + aspect);
        resolution = [unitWidth * scale, unitHeight * scale];
    }

    const ratio = aspectWidth / aspectHeight;
    let width = Math.round(800 * Math.min(1, ratio));
    let height = Math.round(800 * Math.min(1, 1 / ratio));
    if (rotation === 90 || rotation === 270) [width, height] = [height, width];
    return { width, height, videoWidth: resolution[0], videoHeight: resolution[1] };
}
