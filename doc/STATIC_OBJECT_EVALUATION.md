# Static Object Evaluation

This evaluates the experimental `com.axis.scene.frame.experimental.static.v0` source in DataQ 4.0.0 against a 3.3.0 baseline. It is an evaluation-only source: Axis can change or remove it.

## Setup

1. Keep 3.3.0 running on the baseline camera or channel.
2. Install DataQ 4.0.0 on the comparison camera or channel.
3. In **Advanced**, enable **Experimental Static Objects**, then restart DataQ.
4. Confirm `/local/dataq/objectdetections` reports:
  - `source.topic`: `com.axis.scene.frame.experimental.static.v0`
   - `source.static_objects_experimental`: `true`
5. Route the baseline and comparison MQTT messages to distinct prefixes on the same broker. For example, use a broker bridge or forwarding rule to retain the 3.3.0 messages under `dataq-3.3` and rewrite the 4.0.0 messages to `dataq-static`.
6. Run the existing comparison monitor. Replace the prefixes and serial as needed:

```sh
python3 scripts/monitor_detections.py \
  --serial B8A44F3024BB \
  --dataq-prefix dataq-3.3 \
  --ddh-prefix dataq-static \
  --include-synthetic-differences \
  --capture-dir captures/static-object-evaluation
```

## Scenarios

| Scenario | Procedure | Expected 4.0.0 result |
| --- | --- | --- |
| Stationary from first detection | Place a person, vehicle, or other classified object in view without movement for at least 35 seconds. | The object remains in the detection list after the initial update and is republished with `synthetic: true`; it is not removed at 30 seconds. |
| Short stop | Move an object, stop it for 3-10 seconds, then move it again. | `idle` increases during the stop, resets when movement resumes, and the same track continues. |
| Long stop | Move an object, stop it longer than the configured `maxIdle`, then move it again. | The normal DataQ max-idle behavior applies: the inactive transition occurs at the configured threshold, then movement reactivates the track. |
| Temporary loss | Occlude an object briefly, then reveal it. | `Disappeared` does not terminate the cached track. A later update restores the same track unless Axis emits `TrackEnded`. |
| Track end | Let an object leave the scene. | `TrackEnded` produces one inactive record and removes the cached object. |

## Stationary Bike Diagnosis

Set `scene.maxIdle` to `0` for this test so DataQ's optional idle timeout cannot end
the object. Restart DataQ to reset the source counters, move the bike until it appears,
then leave it stationary for at least 70 seconds. Inspect the `source` object from
`/local/dataq/objectdetections` while the bike is stationary.

| Status change | Interpretation |
| --- | --- |
| `synthetic_batches` continues to increase and the bike remains `active: true` with `synthetic: true` | Axis sent no delta; DataQ is retaining and publishing the cached stationary bike. |
| `disappeared_objects` increases | Axis sent `Disappeared`; DataQ intentionally hides the box until Axis reports the object again, while retaining its state for 60 seconds. |
| `track_ended_objects` increases | Axis sent `TrackEnded`; DataQ publishes one `active: false` record and removes the track. |
| `stale_objects` increases | Axis sent neither an update nor a terminal event for 60 seconds; DataQ publishes one `active: false` record and removes the track. |

With tracker publishing enabled, cached stationary objects also publish tracker keepalives
at least every 1.5 seconds until one of the terminal cases above occurs.

## Record

For each scenario, retain the capture files and note the object class, initial detection time, idle duration, inactive transition time, and reactivation or terminal-event time. Compare the 4.0.0 output to 3.3.0 by behavior, not source-local object IDs.
