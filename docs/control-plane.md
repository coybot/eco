# Control plane: cloud vs GCS

The drone daemon and the iOS/Android app read one setting, `control_plane`:
`"aws"` (the default, the Coybot cloud) or `"gcs"` (a Ground Control Station on
the local network). The MQTT topics and REST routes are the same either way.
Only the transport, the authentication and the place where the language model
runs differ.

## Drone side

Set it in the drone's `config.yaml` (see [`config-reference.md`](config-reference.md)):

| Key | Cloud (`aws`) | GCS (`gcs`) |
|---|---|---|
| Broker | AWS IoT Core, mutual TLS with the device certificate in `certs/` | The GCS's mosquitto broker (`mqtt_host`, `mqtt_port`), username/token auth, plain TCP or TLS |
| Images | Uploaded to the cloud | HTTP PUT to the GCS (`images_base_url`) |
| Device Shadow | Live | Stored only; no live push to the drone |

`daemon.py` picks the connection in one place; `gcs_mqtt.py` is the GCS client.

## App side

iOS and Android switch control planes from **Settings → Ground Control Station**
(`ControlPlaneSettingsView.swift`, `GCSSettings.swift`, `MainActivity.kt`).
In GCS mode the app talks to the GCS's HTTP API (default port 8080) and its
MQTT broker (default port 1883), and pairs with a per-operator token instead
of signing in with Apple or Google.

## What is not available in GCS mode

| Feature | Cloud | GCS |
|---|---|---|
| Sign-in | Apple / Google (Cognito) | Pairing token |
| Live video | Kinesis Video Streams WebRTC | Not available |
| Device Shadow push | Yes | No (stored state only) |
