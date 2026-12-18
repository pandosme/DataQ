# DataQ MQTT Topics

All topics are prefixed with the **preTopic** configured in MQTT Settings (e.g. `dataq`).  
Full topic form: `{preTopic}/{topic}/{serial}`

Every payload published via `MQTT_Publish_JSON` automatically receives three extra fields appended by the MQTT layer:

| Field | Type | Description |
|---|---|---|
| `serial` | String | Device serial number |
| `name` | String | Camera name (if configured in MQTT settings) |
| `location` | String | Camera location label (if configured in MQTT settings) |

---

## connect/{serial}

**Retained:** yes  
**Trigger:** On MQTT broker connect / disconnect

### Connected payload
```jsonc
{
  "connected": true,
  "model": "P3245-V",
  "address": "192.168.1.100",
  "labels": ["Human", "Car", "Bike", "Bus", "Truck"],
  "serial": "B8A44F7ADD87",
  "name": "Front entrance",
  "location": "Sweden"
}
```

### Disconnected payload (LWT)
```jsonc
{
  "connected": false,
  "address": "192.168.1.100",
  "serial": "B8A44F7ADD87"
}
```

---

## status/{serial}

**Retained:** no  
**Trigger:** Every 15 minutes and once on connect  
**Enable/disable:** `publish.status`

```jsonc
{
  "model": "P3245-V",
  "Network_Kbps": 1024,
  "CPU_average": 42,
  "Uptime_Hours": 72,
  "serial": "B8A44F7ADD87",
  "name": "Front entrance",
  "location": "Sweden"
}
```

---

## detections/{serial}

**Retained:** no  
**Trigger:** Every detection cycle (~10 Hz). An empty `list` is published once when the scene clears.  
**Enable/disable:** `publish.detections`

```jsonc
{
  "list": [
    {
      "id": "abc123",
      "class": "Human",
      "confidence": 87,
      "x": 412, "y": 530, "w": 80, "h": 200,
      "age": 3.2,
      "idle": 0.0,
      "active": true,
      "timestamp": 1772276400318
    }
  ],
  "serial": "B8A44F7ADD87",
  "name": "Front entrance",
  "location": "Sweden"
}
```

| Field | Type | Description |
|---|---|---|
| `id` | String | Unique tracking ID |
| `class` | String | Detected class label |
| `confidence` | Integer | Detection confidence 0–100 |
| `x`, `y` | Integer | Top-left corner in [0,1000] view space |
| `w`, `h` | Integer | Width and height in [0,1000] view space |
| `age` | Float | Seconds the object has been tracked |
| `idle` | Float | Seconds since last significant movement |
| `active` | Boolean | True while tracked, false on delete |
| `timestamp` | Float | Epoch milliseconds |

---

## tracker/{serial}

**Retained:** no  
**Trigger:** Every detection cycle per tracked object. Final message has `active: false`.  
**Enable/disable:** `publish.tracker`

```jsonc
{
  "id": "abc123",
  "class": "Human",
  "confidence": 87,
  "x": 412, "y": 530, "w": 80, "h": 200,
  "cx": 452, "cy": 630,
  "age": 3.2,
  "idle": 0.0,
  "distance": 13,
  "dx": 45, "dy": -20,
  "bx": 300, "by": 650,
  "active": true,
  "timestamp": 1772276400318,
  "birth": 1772276397000,
  "color": "Blue",
  "color2": "White",
  "face": false,
  "hat": "None",
  "serial": "B8A44F7ADD87",
  "name": "Front entrance",
  "location": "Sweden"
}
```

| Field | Type | Description |
|---|---|---|
| `id` | String | Unique tracking ID |
| `class` | String | Detected class label |
| `confidence` | Integer | Confidence 0–100 |
| `x`, `y`, `w`, `h` | Integer | Bounding box in [0,1000] view space |
| `cx`, `cy` | Integer | Center-of-gravity (bottom-center of box) |
| `age` | Float | Total seconds in scene |
| `idle` | Float | Seconds since last significant movement |
| `distance` | Integer | Percent of 2D view traversed, rounded to the nearest whole percent |
| `dx`, `dy` | Integer | Net displacement from birth position (right/down = positive) |
| `bx`, `by` | Integer | Birth position in [0,1000] |
| `active` | Boolean | False on final delete message |
| `timestamp` | Float | Epoch milliseconds of this update |
| `birth` | Float | Epoch milliseconds when first detected |
| `color` | String | Primary color label _(optional)_ |
| `color2` | String | Secondary color label _(optional)_ |
| `face` | Boolean | Face visible _(optional, humans only)_ |
| `hat` | String | Hat type _(optional, humans only)_ |
| `anomaly` | String | Anomaly reason _(optional)_ |

---

## path/{serial}

**Retained:** no  
**Trigger:** When a tracked object leaves the scene, if it has ≥ 3 sampled positions.  
**Enable/disable:** `publish.path`

```jsonc
{
  "class": "Car",
  "confidence": 91,
  "age": 8.4,
  "distance": 35,
  "dx": 312, "dy": 18,
  "bx": 120, "by": 720,
  "timestamp": 1772276395000,
  "dwell": 1.2,
  "maxSpeed": 4.1,
  "maxIdle": 0.5,
  "id": "abc123",
  "color": "Silver",
  "stitched": true,
  "anomaly": "Wrong way",
  "path": [
    { "x": 120, "y": 720, "d": 0.0, "t": 1772276395.000 },
    { "x": 210, "y": 715, "d": 0.3, "t": 1772276396.200 },
    { "x": 432, "y": 718, "d": 0.0, "t": 1772276398.100, "lat": 55.6034, "lon": 13.0021 }
  ],
  "serial": "B8A44F7ADD87",
  "name": "Front entrance",
  "location": "Sweden"
}
```

| Field | Type | Description |
|---|---|---|
| `class` | String | Detected class label |
| `confidence` | Integer | Max confidence during tracking |
| `age` | Float | Total seconds in scene |
| `distance` | Integer | Percent of 2D view traversed, rounded to the nearest whole percent (can exceed 100) |
| `dx`, `dy` | Integer | Net x/y displacement (right/down = positive) |
| `bx`, `by` | Integer | Birth position in [0,1000] |
| `timestamp` | Float | Epoch milliseconds at birth |
| `dwell` | Float | Max seconds at any single sample point |
| `maxSpeed` | Float | Highest speed detected |
| `maxIdle` | Float | Longest idle period in seconds |
| `id` | String | Unique tracking ID |
| `color`, `color2` | String | Primary/secondary color labels _(optional)_ |
| `face` | Boolean | Face visible _(optional, humans only)_ |
| `hat` | String | Hat type _(optional, humans only)_ |
| `anomaly` | String | Anomaly reason _(optional)_ |
| `stitched` | Boolean | `true` if merged from multiple segments — **only present when stitched**, omitted otherwise |
| `path[].x`, `.y` | Integer | Sample position in [0,1000] |
| `path[].d` | Float | Seconds dwelled at this position |
| `path[].lat`, `.lon` | Float | Geographic coordinates _(optional, requires Geospace)_ |

---

## occupancy/{serial}

Whole-frame fallback — published when **no polygon areas are configured**.

**Retained:** no  
**Trigger:** On change (hold-down debounce: increases immediately, decreases after `holdTime` seconds).  
**Enable/disable:** `publish.occupancy`

```jsonc
{
  "occupancy": {
    "Human": 3,
    "Car": 1
  },
  "timestamp": 1772276400318,
  "serial": "B8A44F7ADD87",
  "name": "Front entrance",
  "location": "Sweden"
}
```

`occupancy` is a dynamic object keyed by class name. Classes with count zero are omitted.

---

## occupancy/{serial}/{area_name}

Per-area topic — published for **each configured polygon area** instead of the whole-frame topic above.

**Retained:** no  
**Trigger:** On change (hold-down debounce: increases immediately, decreases after `holdTime` seconds).  
**Enable/disable:** `publish.occupancy`

```jsonc
{
  "occupancy": {
    "Human": 2,
    "Car": 0
  },
  "area": "Entrance",
  "timestamp": 1772276400318,
  "serial": "B8A44F7ADD87",
  "name": "Front entrance",
  "location": "Sweden"
}
```

`occupancy` contains all class labels that have been counted at least once in this area (zero values are included once a class has appeared). `area` is the user-defined name of the polygon zone.

---

## event/{serial}/{eventTopic}

**Retained:** no  
**Trigger:** On subscribed camera event  
**Enable/disable:** `publish.events`

`{eventTopic}` mirrors the Axis event topic suffix (e.g. `acap/DataQ/anomaly`, `VideoSource/DayNightVision`).

```jsonc
{
  "timestamp": 1772276400318,
  "active": true,
  "serial": "B8A44F7ADD87",
  "name": "Front entrance",
  "location": "Sweden"
}
```

Additional fields are event-specific and come from the Axis event system.

---

## geospace/{serial}

**Retained:** no  
**Trigger:** Every tracker update when Geospace calibration is active  
**Enable/disable:** `publish.geospace`

```jsonc
{
  "class": "Human",
  "lat": 55.603421,
  "lon": 13.002187,
  "age": 3.2,
  "idle": 0.0,
  "id": "abc123",
  "active": true,
  "confidence": 87,
  "distance": 13,
  "serial": "B8A44F7ADD87",
  "name": "Front entrance",
  "location": "Sweden"
}
```

---

## image/{serial}

**Retained:** no  
**Trigger:** Immediately when enabled; then daily at 12:00 local time  
**Enable/disable:** `publish.image`

The image uses a camera-supported native JPEG resolution with the same aspect
ratio as the live video. DataQ prefers a width of at least 640 pixels and uses
the largest available smaller width if necessary. If no compatible JPEG
resolution is available, the image is not published and a warning is logged.
The image and video are captured separately, so they do not represent the same
instant.

```jsonc
{
  "rotation": 0,
  "aspect": "16:9",
  "timestamp": 1772276400318,
  "image": "<base64-encoded JPEG>",
  "serial": "B8A44F7ADD87",
  "name": "Front entrance",
  "location": "Sweden"
}
```

| Field | Type | Description |
|---|---|---|
| `rotation` | Integer | Camera rotation in degrees (0, 90, 180, 270) |
| `aspect` | String | Camera aspect ratio (e.g. `16:9`, `4:3`) |
| `timestamp` | Float | Epoch milliseconds of capture |
| `image` | String | Base64-encoded JPEG |
