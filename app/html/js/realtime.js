function connectCameraFeed(feed, onMessage, onStatus) {
    let source = null;
    let retry = null;
    let closed = false;

    function connect() {
        retry = null;
        if (closed) return;
        if (source) source.close();
        onStatus('connecting');
        source = new EventSource('realtime/' + feed);
        source.onopen = () => onStatus('connected');
        source.onmessage = event => {
            try {
                const envelope = JSON.parse(event.data);
                if (typeof envelope.topic !== 'string' || typeof envelope.payload !== 'string') {
                    throw new Error('Invalid camera event envelope');
                }
                onMessage({
                    topic: envelope.topic,
                    destinationName: envelope.topic,
                    payloadString: envelope.payload
                });
            } catch (error) {
                console.error('Camera event processing failed:', error);
                onStatus('disconnected');
                showToast('Unable to process camera event. See browser Console.', 'warning');
            }
        };
        source.onerror = () => {
            onStatus('disconnected');
            if (source.readyState === EventSource.CLOSED && retry === null) {
                retry = setTimeout(connect, 5000);
            }
        };
    }

    function close() {
        closed = true;
        if (retry !== null) clearTimeout(retry);
        if (source) source.close();
    }

    window.addEventListener('pagehide', close);
    window.addEventListener('pageshow', event => {
        if (event.persisted) {
            closed = false;
            connect();
        }
    });
    connect();
    return { close };
}
