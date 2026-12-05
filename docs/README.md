# Coybot eco docs

Docs for the mobile client and the drone SDK in this repository. The public
product documentation is at [coy.bot/docs](https://coy.bot/docs).

## Getting started

- **[Install on a companion computer](install-companion.md)**: Orin, Raspberry Pi.

## Reference

- **[Config reference](config-reference.md)**: every `config.yaml` key.
- **[SDK reference](sdk-reference.md)**: `drone.common.drone_sdk` functions.
- **[Control plane](control-plane.md)**: cloud vs local GCS, what changes in GCS mode.

## How it fits together

- **[Command flow](command-flow.md)**: a chat message's path from the app to a
  MAVLink command on the flight controller.
- **[WiFi provisioning](provisioning.md)**: the hotspot onboarding flow and the
  drone's `/info`/`/configure` HTTP contract.
- **[Certificates](certificates.md)**: the AWS IoT claim certificate and
  provisioning template.
- **[Follow a target](follow-target.md)**
- **[Offline-first](offline-first.md)**: the phone-hosted Core ML path.
