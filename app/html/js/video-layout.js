function getVideoLayout(device, rotation) {
    const resolution = device && device.videoResolution;
    if (!resolution || !Number.isInteger(resolution.width) || resolution.width <= 0 ||
        !Number.isInteger(resolution.height) || resolution.height <= 0) {
        console.error('Camera did not provide a native video resolution');
        showToast('Unable to determine the camera video resolution. Check the application logs.', 'danger');
        return null;
    }

    let width = 800;
    let height = Math.max(1, Math.round(width * resolution.height / resolution.width));
    if (rotation === 90 || rotation === 270) [width, height] = [height, width];
    return { width, height, videoWidth: resolution.width, videoHeight: resolution.height };
}
