# DataQ OS13 detection access experiment

Branch: `3_3_0_OS13_Test`, based on `main` (DataQ 3.3.0).
The full DataQ application is unchanged. This separate `dataqprobe` ACAP has
no GUI, MQTT, Data Hub dependency, or application logic.

## Findings on back.internal

Tested on 2026-10-15 with AXIS OS 13.2.1 and AOA 1.29.4, aarch64.

AOA consumes detection services directly. Its ELF dependencies and imported
symbols include:

| Library | Relevant imports |
| --- | --- |
| `libvideo-object-detection-subscriber.so.0` | `video_object_detection_subscriber_create`, `_subscribe`, `_set_get_detection_callback` |
| `libvideo_scene_subscriber.so.1` | `video_scene_subscriber_create`, `_subscribe`, `_set_on_message_arrived_callback` |

AOA's manifest requests `com.axis.VideoObjectDetection1.Scene.*` and
`com.axis.VideoSceneManager1.Scene.*`. Its Data Hub ACL grants access to
AOA result topics; those declarations do not explain its incoming detections.
The binary contains both subscriber paths, but this investigation did not
trace which path AOA selects for each scenario or camera configuration.

The D-Bus transport policy allows the `addon` group to address both scene
interfaces. **The services also perform method-level authorization.**
Being able to send a D-Bus message is not permission to subscribe.

### Observed results

| Test | Result |
| --- | --- |
| Package with AOA-style method declarations, schema 2.0.0 | Installation rejected, code 54: no valid schemas found. The camera validated against its default v2.2.0 allowlist, which excludes these methods. |
| Package without private method declarations, schema 2.0.0 | Installed successfully as `acap-dataqprobe`, UID 991, group `addon`, supplementary group `video`. Developer Mode was already installed. |
| VOD subscription as `acap-dataqprobe` | `VideoObjectDetection1.Error.Unauthorized`: no rule grants `scene.subscribesocket`. Also reproduced through `acapctl start`. |
| Scene channel query and subscription as `acap-dataqprobe` | `VideoSceneManager1.Error.Unauthorized`: no rule grants either method. |
| VOD subscription as root or existing AOA user | Passed authorization, then returned `VideoObjectDetection1.Error.Disabled: DLPU disabled`. |
| VOD retest as `acap-dataqprobe`, after user enabled VOD | Still rejected with `VideoObjectDetection1.Error.Unauthorized`. |
| VOD retest as existing AOA user, after user enabled VOD | Succeeded; 101 socket reads, 91,797 bytes over ten seconds. |
| Scene protobuf subscription as root | Succeeded; 19 socket reads, 543 bytes over five seconds. |
| Same Scene subscription as existing AOA user, UID 997 | Succeeded; 19 socket reads, 494 bytes over five seconds. |

The AOA-user controls ran this probe using `su`; they did not start or modify
AOA or grant its permissions to the probe's account. They prove that the
existing identity has access, not that a third-party ACAP can acquire it.

AOA was stopped during the initial tests. Other ACAPs, including DetectX, were running. No DLPU setting,
camera authorization policy, Developer Mode configuration, or existing app
configuration was changed by the probe. The user subsequently enabled VOD,
after which the VOD identity comparison was repeated. Installing the probe used the camera's existing
Developer Mode behavior, which also enabled SSH access for the probe account.
The probe is installed with automatic startup disabled and exits after testing.

### Conclusion

AOA has working, identity-specific access to the direct scene interfaces on
this camera. Copying its manifest permissions into an unsigned DataQ package
does not reproduce that access. Omitting the permissions gets past installation
but fails service authorization. Schema 2.0.0 is not sufficient by itself.

An Axis-approved authorization mechanism, such as an appropriate signing or
vendor-specific schema arrangement, needs to be investigated with Axis before
using this route in a normally installed third-party application. This test
does not establish which approval arrangements Axis offers. The Data Hub path
in branch `4.0.0` remains the existing alternative in this repository.

Raw payload access was established for both Scene Manager and VOD using the
existing AOA identity, but not for the independent probe identity. Scene Manager is the video-scene/motion description interface and is
not necessarily a substitute for VOD classification. The probe logs raw socket
reads without frame reassembly or protobuf decoding; counts are not object or
frame counts, and heartbeat/empty scene messages are not proof of objects.
VOD payload delivery was verified after the user enabled the service; classified
object contents have not yet been decoded or validated.

## Build

From the repository root:

```sh
docker build -f probe/Dockerfile -t dataq-os13-probe .
container=$(docker create dataq-os13-probe)
docker cp "$container":/opt/app/DataQ_OS13_Detection_Probe_3_3_0_aarch64.eap .
docker rm "$container"
```

The probe uses SDK 12.11.0, aarch64 by default. The packaged manifest was
verified to retain `schemaVersion: 2.0.0`.

The SDK normally rewrites schema 2.0.0 to 2.2.0. The experimental Dockerfile
uses `--disable-manifest-validation` to prevent that rewrite and allow building
the private-interface test case. This disables SDK schema validation, not
camera-side package validation or method authorization. Compilation still uses
`-Wall -Wextra -Werror`.

To build the AOA-style profile that the test camera rejected:

```sh
docker build -f probe/Dockerfile --build-arg MANIFEST=manifest-aoa.json \
    -t dataq-os13-probe-aoa .
```

Both profiles have the same app identity and output package name; extract the
desired profile before installing. They cannot be installed side by side.

## Camera Commands

Transfer the package to `/tmp` using your existing SSH credentials, then run:

```sh
acapctl install /tmp/DataQ_OS13_Detection_Probe_3_3_0_aarch64.eap
acapctl start dataqprobe
journalctl --no-pager -t dataqprobe -n 40
```

Normal ACAP startup tests VOD for up to 30 seconds. To test both services
explicitly as the independent ACAP user, run from a root SSH session:

```sh
su -s /bin/sh acap-dataqprobe -c '/usr/local/packages/dataqprobe/dataqprobe vod 5'
su -s /bin/sh acap-dataqprobe -c '/usr/local/packages/dataqprobe/dataqprobe scene 5'
```

Do not interpret a root invocation as evidence of ordinary ACAP access.
Exit status is nonzero on subscription failure or if no payload is received.
Subscriptions have bounded timeouts and are released on normal exit or signals.

## Direct Transport Details

The probe calls the system bus and receives the socket via a Unix FD list.

| Service | Object path | Interface | Subscribe inputs | Subscribe outputs |
| --- | --- | --- | --- | --- |
| `com.axis.VideoObjectDetection1` | `/com/axis/VideoObjectDetection1` | `com.axis.VideoObjectDetection1.Scene` | `a{si}` options, `i` channel | `h` FD index, `u` subscription |
| `com.axis.VideoSceneManager1` | `/com/axis/VideoSceneManager1` | `com.axis.VideoSceneManager1.Scene` | `i` format, `i` channel, `a{sb}` options | `h` FD index, `i` subscription |

The VOD option `RECEIVE_EMPTY_HITS` and Scene option `BOUNDINGBOX_ENABLED` were
verified in the camera's subscriber libraries. Channel zero is used.
Scene format is the SDK's `SCENE_PROTO_1` (3). Its network-endian 32-bit header
contains total frame length including the four header bytes, followed by
protobuf data described by the SDK's `usr/share/protobuf/scene.proto`.