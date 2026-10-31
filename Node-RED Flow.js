// Axis scene metadata (static-object experimental stream) -> DataQ-style detections + tracker
//
// Inputs:  MQTT messages from the camera, plus a message with topic "tick" every second
//          (inject node). Ticks keep trackers publishing when the camera sends nothing.
// Outputs (set the Function node to 2 outputs):
//   1  topic "detections": snapshot of all valid, active objects on every camera message;
//                          on a tick only objects that just went inactive (idle or lost)
//   2  topic "tracker":    per object: immediately when it passes the filters, on each
//                          significant move, at least every PUBLISH_INTERVAL seconds, and
//                          a final active:false when it ends or exceeds MAX_IDLE
//
// Field names and definitions follow DataQ (app/ObjectDetection.c):
//   x,y,w,h,cx,cy,bx,by,dx,dy in 0..1000 (top-left origin); cx/cy = centre or bottom (COG)
//   age/idle/maxIdle in seconds; distance in % of frame (0..1000 / 10); speed = distance
//   units per second; timestamp/birth in ms epoch (camera clock).
// Differences from DataQ, as requested:
//   id = a number from 1, given when an object first passes the filters, so objects that
//   are never reported use no numbers (the Axis UUID is only used internally; a renamed
//   track keeps its number), confidence/class = best score seen, color/color2 = colours
//   seen at the best score.
//
// Object life cycle:
//   tracked -> valid (published) -> [idle > MAX_IDLE] -> inactive (active:false sent once,
//   then ignored silently) -> moves again: new object with a new id, or lost: dropped silently.
//
// Axis track rules: new ID -> add; same ID -> update; omitted ID -> unchanged (still
// present); Rename from_id -> to_id; Disappeared -> hidden; TrackEnded -> remove.

// ---- Settings ----
const MIN_CONFIDENCE = 50;   // 0..100  a track becomes valid once its best score reaches this
const MIN_WIDTH = 10;        // 0..1000 DataQ defaults for valid box size
const MIN_HEIGHT = 10;
const MAX_WIDTH = 800;
const MAX_HEIGHT = 800;
const MIN_AGE = 1.0;         // s  also require this age before reporting (0 = like DataQ)
const MOVE_THRESHOLD = 50;   // 0..1000 centre movement that counts as moving (DataQ: 50)
const MAX_IDLE = 30;         // s  idle longer than this -> active:false, then ignored (0 = off)
const PUBLISH_INTERVAL = 2;  // s  republish a tracker at least this often while active
const STALE = 60;            // s  drop tracks with no update and no TrackEnded
/** @type {string} */
const COG = "bottom";        // "center" (DataQ default) or "bottom" (feet / wheels)

// ---- Helpers ----
const NAMES = {
    human: "Human", human_face: "Head", human_head: "Head", head: "Head", face: "Head",
    car: "Car", truck: "Truck", bus: "Bus", motorcycle_bicycle: "Bike", bike: "Bike",
    vehicle: "Vehicle", vehicle_other: "Other", license_plate: "LicensePlate", animal: "Animal"
};
/** @param {string} s */
function niceName(s) {
    if (!s) return s;
    const k = String(s).toLowerCase();
    return NAMES[k] || k.charAt(0).toUpperCase() + k.slice(1);
}
/** @param {number} v */
function round1(v) { return Math.round(v * 10) / 10; }

// Published objects are built field by field, so internal state never leaks out.
/** @param {any} o @param {any} t */
function addColors(o, t) {
    if (t.color) o.color = t.color;
    if (t.color2) o.color2 = t.color2;
    return o;
}
/** @param {any} t @param {boolean} active */
function detectionJson(t, active) {
    return addColors({
        class: t.class, confidence: t.confidence, age: t.age,
        distance: Math.floor(t.distance / 10),
        x: t.x, y: t.y, w: t.w, h: t.h, cx: t.cx, cy: t.cy, dx: t.dx, dy: t.dy,
        timestamp: t.timestamp, idle: t.idle, id: t.num, active: active
    }, t);
}
/** @param {any} t @param {boolean} active */
function trackerJson(t, active) {
    return addColors({
        class: t.class, confidence: t.confidence, age: t.age,
        distance: Math.floor(t.distance / 10), directions: t.directions,
        x: t.x, y: t.y, w: t.w, h: t.h, cx: t.cx, cy: t.cy, dx: t.dx, dy: t.dy,
        bx: t.bx, by: t.by, timestamp: t.timestamp, birth: t.birth,
        idle: t.idle, maxIdle: t.maxIdle, speed: t.speed, maxSpeed: t.maxSpeed,
        id: t.num, active: active
    }, t);
}

/** @type {any[]} */
const detectionMsgs = [];
/** @type {any[]} */
const trackerMsgs = [];

/**
 * Update one camera channel with a camera message (p) or a tick (p = null).
 * @param {string} channel @param {any} p
 */
function processChannel(channel, p) {
    const key = "scene_tracker_" + channel;
    const tracks = flow.get(key) || {};
    let seq = flow.get(key + "_seq") || 0;       // last id handed out (reported objects only)
    let clock = flow.get(key + "_clock");        // camera time vs local time at last message

    let now;
    if (p) {
        now = Date.parse(p.timestamp) || Date.now();
        clock = { cam: now, local: Date.now() };
    } else {
        if (!clock) return;
        now = clock.cam + (Date.now() - clock.local);   // camera clock, advanced locally
    }
    /** @type {any[]} */
    const detections = [];

    /** @param {any} t */
    function refresh(t) {
        t.age = round1((now - t.birth) / 1000);
        t.idle = round1((now - t.lastMove) / 1000);
        if (t.idle > t.maxIdle) t.maxIdle = t.idle;
    }
    /** @param {any} t @param {boolean} active */
    function publishTracker(t, active) {
        t.lastPublish = now;
        trackerMsgs.push({ topic: "tracker", payload: trackerJson(t, active) });
    }
    /** @param {any} t @param {number} cx @param {number} cy */
    function newLife(t, cx, cy) {             // a new object: fresh path, id given when valid
        t.num = 0;
        t.valid = false; t.ignored = false;
        t.bx = cx; t.by = cy; t.dx = 0; t.dy = 0;
        t.birth = now; t.lastMove = now; t.prevX = cx; t.prevY = cy;
        t.distance = 0; t.speed = 0; t.maxSpeed = 0; t.maxIdle = 0; t.directions = 0;
        t.prevAngle = null; t.lastPublish = 0;
    }
    /** @param {any} t */
    function passesFilters(t) {
        return t.confidence >= MIN_CONFIDENCE &&
            t.w >= MIN_WIDTH && t.h >= MIN_HEIGHT && t.w <= MAX_WIDTH && t.h <= MAX_HEIGHT &&
            (now - t.birth) / 1000 >= MIN_AGE;
    }

    // ---- Camera detections ----
    (p && p.detections || []).forEach(function (/** @type {any} */ d) {
        const id = d.object_track_id;
        const bb = d.bounding_box;
        if (!id || !bb) return;

        const x = Math.round(bb.left * 1000);
        const y = Math.round(bb.top * 1000);
        const w = Math.max(0, Math.round(bb.right * 1000) - x);
        const h = Math.max(0, Math.round(bb.bottom * 1000) - y);
        const cx = x + Math.floor(w / 2);
        const cy = COG === "bottom" ? y + h : y + Math.floor(h / 2);

        let t = tracks[id];
        if (!t) {
            t = tracks[id] = {
                id: id, class: "Unknown", confidence: 0, color: null, color2: null,
                colorScore: 0, color2Score: 0, hidden: false, timestamp: now
            };
            newLife(t, cx, cy);
        }

        // Best class and colours. Colours have no score of their own in this stream,
        // so each is ranked by the class score it arrived with.
        const cls = d.class;
        if (cls && cls.type) {
            const score = Math.round((cls.score || 0) * 100);
            if (score > t.confidence || t.class === "Unknown") {
                t.confidence = score;
                t.class = niceName(cls.type);
            }
            const c1 = cls.color || cls.upper_clothing_color;
            const c2 = cls.lower_clothing_color;
            if (c1 && score >= t.colorScore) { t.color = niceName(c1); t.colorScore = score; }
            if (c2 && score >= t.color2Score) { t.color2 = niceName(c2); t.color2Score = score; }
        }

        // Movement (DataQ): only moves of MOVE_THRESHOLD count; below that it idles.
        const step = Math.hypot(cx - t.prevX, cy - t.prevY);
        let moved = step >= MOVE_THRESHOLD;
        if (moved && t.ignored) {              // an ignored object moves again: new object
            newLife(t, cx, cy);
            moved = false;
        } else if (moved) {
            const angle = Math.atan2(cy - t.prevY, cx - t.prevX);
            if (t.prevAngle !== null) {
                let delta = Math.abs(angle - t.prevAngle);
                if (delta > Math.PI) delta = 2 * Math.PI - delta;
                if (delta > Math.PI / 4) t.directions++;
            }
            t.prevAngle = angle;
            t.distance += step;
            t.lastMove = now;
            t.prevX = cx;
            t.prevY = cy;
        }

        Object.assign(t, { x: x, y: y, w: w, h: h, cx: cx, cy: cy,
                           dx: cx - t.bx, dy: cy - t.by, timestamp: now, hidden: false });
        refresh(t);
        if (t.age > 1) t.speed = Math.floor(t.distance / t.age + 0.5);
        if (t.speed > t.maxSpeed) t.maxSpeed = t.speed;
        if (moved && t.valid) publishTracker(t, true);
    });

    // ---- Camera track events ----
    /** @type {any[]} */
    const lost = [];
    (p && p.track_events || []).forEach(function (/** @type {any} */ e) {
        const id = e.object_track_id;
        switch (e.type) {
            case "Rename": {
                const from = tracks[e.from_id];
                if (!from) break;
                const into = tracks[e.to_id];
                if (into) {                      // keep the older path and the better class
                    if (into.birth < from.birth) {
                        ["num", "birth", "bx", "by", "distance", "directions", "maxSpeed", "maxIdle",
                         "valid", "ignored", "lastPublish"].forEach(function (k) { from[k] = into[k]; });
                    }
                    if (!from.num && into.num) {         // only the other track was reported: keep its id
                        ["num", "valid", "ignored", "lastPublish"].forEach(function (k) { from[k] = into[k]; });
                    }
                    if (into.confidence > from.confidence) { from.confidence = into.confidence; from.class = into.class; }
                    if (into.color && into.colorScore > from.colorScore) { from.color = into.color; from.colorScore = into.colorScore; }
                    if (into.color2 && into.color2Score > from.color2Score) { from.color2 = into.color2; from.color2Score = into.color2Score; }
                }
                from.id = e.to_id;
                tracks[e.to_id] = from;
                delete tracks[e.from_id];
                break;
            }
            case "Disappeared":
                if (tracks[id]) tracks[id].hidden = true;
                break;
            case "TrackEnded":
                if (tracks[id]) { lost.push(tracks[id]); delete tracks[id]; }
                break;
            default:
                node.warn("Unknown track event: " + e.type);
        }
    });

    // Tracks that stopped updating without a TrackEnded.
    Object.keys(tracks).forEach(function (id) {
        if ((now - tracks[id].timestamp) / 1000 > STALE) { lost.push(tracks[id]); delete tracks[id]; }
    });

    // ---- State per object ----
    Object.keys(tracks).forEach(function (id) {
        const t = tracks[id];
        refresh(t);
        if (t.ignored) return;                           // idle too long: silent until it moves
        if (!t.valid) {
            if (!passesFilters(t)) return;               // tracked, not reported
            t.valid = true;
            t.num = ++seq;                               // number only objects that are reported
            publishTracker(t, true);                     // publish as soon as it passes
        }
        if (MAX_IDLE > 0 && t.idle > MAX_IDLE) {         // report inactive once, then ignore
            t.ignored = true;
            detections.push(detectionJson(t, false));
            publishTracker(t, false);
            return;
        }
        if (t.hidden) return;
        if (p) detections.push(detectionJson(t, true));
        if ((now - t.lastPublish) / 1000 >= PUBLISH_INTERVAL) publishTracker(t, true);
    });

    // Lost objects: final active:false, unless never reported or already ignored.
    lost.forEach(function (t) {
        if (!t.valid || t.ignored) return;
        refresh(t);
        detections.push(detectionJson(t, false));
        publishTracker(t, false);
    });

    flow.set(key, tracks);
    flow.set(key + "_seq", seq);
    flow.set(key + "_clock", clock);
    if (detections.length) detectionMsgs.push({ topic: "detections", channel: channel, payload: detections });
}

// ---- Dispatch ----
const CHANNELS = "scene_tracker_channels";
if (msg.topic === "tick") {
    (flow.get(CHANNELS) || []).forEach(function (/** @type {string} */ ch) { processChannel(ch, null); });
} else {
    let p = msg.payload;
    if (typeof p === "string") {
        try { p = JSON.parse(p); } catch (e) { node.warn("Payload is not JSON"); return null; }
    }
    if (!p || typeof p !== "object") return null;
    const channel = String(p.channel_id !== undefined ? p.channel_id : 1);
    const channels = flow.get(CHANNELS) || [];
    if (channels.indexOf(channel) < 0) { channels.push(channel); flow.set(CHANNELS, channels); }
    processChannel(channel, p);
}

return [detectionMsgs.length ? detectionMsgs : null, trackerMsgs.length ? trackerMsgs : null];
